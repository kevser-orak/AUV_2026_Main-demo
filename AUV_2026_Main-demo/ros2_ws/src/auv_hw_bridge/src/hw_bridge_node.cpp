#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>

#include <thread>
#include <mutex>
#include <vector>
#include <chrono>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

// Wire protocol constants. These MUST match stm/auv_stm32f401/Core/Inc/comm_protocol.h.
static constexpr uint8_t COMM_SYNC0 = 0xAA;
static constexpr uint8_t COMM_SYNC1 = 0xBB;
static constexpr uint8_t COMM_MSG_TELEMETRY = 0x01;
static constexpr uint8_t COMM_MSG_CONTROL = 0x10;
static constexpr size_t  COMM_FRAME_OVERHEAD = 5;   // sync*2 + size + msgid + checksum
static constexpr uint8_t CONTROL_PAYLOAD_SIZE = 26; // flags + 6 floats + solenoid

#pragma pack(push, 1)
struct TelemetryPayload {
    float imu_ax, imu_ay, imu_az;   // m/s^2 or g
    float imu_gx, imu_gy, imu_gz;   // rad/s or deg/s
    float mag_x, mag_y, mag_z;      // uT
    float pressure_pascal;          // Pa
    float depth_m;                  // meters
    float water_temp_c;             // °C
    float esc_voltage;              // Volts
    float esc_current;              // Amperes
    uint32_t esc_erpm[6];           // eRPM (6 Motors)
    uint8_t esc_temp;               // °C
    uint8_t is_armed;               // Arm state
};
#pragma pack(pop)

class HWBridgeNode : public rclcpp::Node {
public:
    HWBridgeNode() : Node("hw_bridge_node"), fd_(-1), running_(true), is_armed_(false) {
        // Declare Parameters
        this->declare_parameter("port", "/dev/ttyACM0");
        this->declare_parameter("baudrate", 115200);
        this->declare_parameter("use_mock", true);
        this->declare_parameter("heartbeat_period", 0.02); // 50 Hz control send
        this->declare_parameter("pole_pairs", 7); // Default 7 for typical AUV thrusters
        this->declare_parameter("elevator_offset", 0.0); // Offset for vertical elevator motors
        // No thruster command for this long -> send neutral and drop the arm bit.
        // Without this the bridge happily retransmits the last command it ever
        // received at 50 Hz forever, which keeps the STM32's own 500 ms failsafe
        // permanently fed: if the control stack crashes mid-run the vehicle just
        // keeps thrusting at whatever it was doing when the crash happened.
        this->declare_parameter("command_timeout_sec", 0.5);

        port_ = this->get_parameter("port").as_string();
        baudrate_ = this->get_parameter("baudrate").as_int();
        use_mock_ = this->get_parameter("use_mock").as_bool();
        heartbeat_period_ = this->get_parameter("heartbeat_period").as_double();
        pole_pairs_ = this->get_parameter("pole_pairs").as_int();

        RCLCPP_INFO(this->get_logger(), "Initializing Harmonized HW Bridge. Port: %s, Mock Mode: %d", 
                    port_.c_str(), use_mock_);

        // Initialize state variables
        thruster_cmds_.assign(6, 0.0);
        // Seed both stamps from the node clock so they can never be compared
        // against a Time built on a different clock source.
        last_cmd_time_ = this->now();
        last_arm_time_ = last_cmd_time_;

        // Create Publishers
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/sensor/imu/raw", 10);
        mag_pub_ = this->create_publisher<sensor_msgs::msg::MagneticField>("/sensor/mag", 10);
        pressure_pub_ = this->create_publisher<sensor_msgs::msg::FluidPressure>("/sensor/pressure", 10);
        depth_pub_ = this->create_publisher<std_msgs::msg::Float32>("/sensor/depth", 10);
        water_temp_pub_ = this->create_publisher<std_msgs::msg::Float32>("/sensor/water_temp", 10);
        esc_voltage_pub_ = this->create_publisher<std_msgs::msg::Float32>("/sensor/esc_voltage", 10);
        esc_current_pub_ = this->create_publisher<std_msgs::msg::Float32>("/sensor/esc_current", 10);
        esc_erpm_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/sensor/esc_erpm", 10);
        esc_rpm_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/sensor/esc_rpm", 10);

        // Create Subscribers
        thruster_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/control/thrusters", 10,
            std::bind(&HWBridgeNode::thruster_callback, this, std::placeholders::_1));

        arm_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/control/arm", 10,
            std::bind(&HWBridgeNode::arm_callback, this, std::placeholders::_1));

        solenoid_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/control/solenoid", 10,
            std::bind(&HWBridgeNode::solenoid_callback, this, std::placeholders::_1));

        // Start serial or mock
        if (!use_mock_) {
            connect_serial();
            rx_thread_ = std::thread(&HWBridgeNode::rx_loop, this);
        } else {
            mock_timer_ = this->create_wall_timer(
                std::chrono::milliseconds(20), // 50 Hz
                std::bind(&HWBridgeNode::mock_sensor_publish, this));
            RCLCPP_WARN(this->get_logger(), "Running in MOCK MODE. Simulating STM32 telemetry data.");
        }

        // Periodic TX timer to send control commands to STM32
        tx_timer_ = this->create_wall_timer(
            std::chrono::duration<double>(heartbeat_period_),
            std::bind(&HWBridgeNode::tx_heartbeat_loop, this));
    }

    ~HWBridgeNode() {
        cleanup();
    }

private:
    void cleanup() {
        running_ = false;
        if (fd_ != -1) {
            close(fd_);
            fd_ = -1;
        }
        if (rx_thread_.joinable()) {
            rx_thread_.join();
        }
    }

    void connect_serial() {
        while (running_ && rclcpp::ok()) {
            RCLCPP_INFO(this->get_logger(), "Connecting to STM32 on %s...", port_.c_str());
            fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
            if (fd_ != -1) {
                // Clear O_NDELAY flag so normal VMIN/VTIME blocking behaviors apply
                fcntl(fd_, F_SETFL, 0);

                struct termios tty;
                std::memset(&tty, 0, sizeof(tty));
                if (tcgetattr(fd_, &tty) != 0) {
                    RCLCPP_ERROR(this->get_logger(), "Failed to get tc attribute. Retrying...");
                    close(fd_);
                    fd_ = -1;
                    std::this_thread::sleep_for(std::chrono::seconds(2));
                    continue;
                }

                speed_t speed = B115200;
                switch (baudrate_) {
                    case 9600:   speed = B9600;   break;
                    case 19200:  speed = B19200;  break;
                    case 38400:  speed = B38400;  break;
                    case 57600:  speed = B57600;  break;
                    case 115200: speed = B115200; break;
                    case 230400: speed = B230400; break;
                    case 460800: speed = B460800; break;
                    case 921600: speed = B921600; break;
                    default:
                        RCLCPP_WARN(this->get_logger(), "Unsupported baudrate %d, falling back to 115200", baudrate_);
                        break;
                }

                cfsetospeed(&tty, speed);
                cfsetispeed(&tty, speed);

                tty.c_cflag &= ~PARENB;
                tty.c_cflag &= ~CSTOPB;
                tty.c_cflag &= ~CSIZE;
                tty.c_cflag |= CS8;
                tty.c_cflag &= ~CRTSCTS;
                tty.c_cflag |= CREAD | CLOCAL;

                tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
                tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
                tty.c_oflag &= ~OPOST;

                tty.c_cc[VMIN] = 0;
                tty.c_cc[VTIME] = 1;

                if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
                    RCLCPP_ERROR(this->get_logger(), "Failed to set tc attribute. Retrying...");
                    close(fd_);
                    fd_ = -1;
                    std::this_thread::sleep_for(std::chrono::seconds(2));
                    continue;
                }

                tcflush(fd_, TCIOFLUSH);
                RCLCPP_INFO(this->get_logger(), "Successfully connected to STM32.");
                break;
            } else {
                RCLCPP_ERROR(this->get_logger(), "Failed to open port. Retrying in 2 seconds...");
                std::this_thread::sleep_for(std::chrono::seconds(2));
            }
        }
    }

    void rx_loop() {
        std::vector<uint8_t> buffer;
        const uint8_t HEADER_1 = 0xAA;
        uint8_t read_buf[256];

        while (running_ && rclcpp::ok()) {
            if (fd_ == -1) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }

            int n = read(fd_, read_buf, sizeof(read_buf));
            if (n < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    continue;
                }
                RCLCPP_ERROR(this->get_logger(), "Serial read error: %s. Reconnecting...", std::strerror(errno));
                close(fd_);
                fd_ = -1;
                connect_serial();
                continue;
            } else if (n == 0) {
                continue;
            }

            buffer.insert(buffer.end(), read_buf, read_buf + n);

            while (buffer.size() >= 5) {
                auto it = std::adjacent_find(buffer.begin(), buffer.end(), [](uint8_t a, uint8_t b) {
                    return a == 0xAA && b == 0xBB;
                });

                if (it == buffer.end()) {
                    uint8_t last_byte = buffer.back();
                    buffer.clear();
                    if (last_byte == HEADER_1) {
                        buffer.push_back(HEADER_1);
                    }
                    break;
                }

                if (it != buffer.begin()) {
                    buffer.erase(buffer.begin(), it);
                }

                if (buffer.size() < 4) {
                    break;
                }

                uint8_t payload_size = buffer[2];
                uint8_t msg_id = buffer[3];
                size_t total_packet_len = COMM_FRAME_OVERHEAD + payload_size;

                // Validate the header BEFORE trusting the length byte. A bogus
                // size taken at face value makes us wait for -- and then
                // discard -- up to 260 bytes, which throws away several valid
                // frames that were sitting right behind it. The only frame the
                // STM32 ever sends us is telemetry, so anything else is a
                // false sync inside a payload: drop one byte and re-scan.
                if (msg_id != COMM_MSG_TELEMETRY || payload_size != sizeof(TelemetryPayload)) {
                    buffer.erase(buffer.begin());
                    continue;
                }

                if (buffer.size() < total_packet_len) {
                    break;
                }

                std::vector<uint8_t> packet(buffer.begin(), buffer.begin() + total_packet_len);
                buffer.erase(buffer.begin(), buffer.begin() + total_packet_len);

                parse_packet(packet);
            }
        }
    }

    void parse_packet(const std::vector<uint8_t>& packet) {
        uint8_t checksum = packet.back();
        uint8_t calculated_checksum = 0;
        for (size_t i = 0; i < packet.size() - 1; ++i) {
            calculated_checksum += packet[i];
        }

        if (checksum != calculated_checksum) {
            RCLCPP_WARN(this->get_logger(), "Checksum mismatch for incoming serial packet!");
            return;
        }

        // rx_loop has already established msg_id and payload_size; anything
        // that reaches here is a well-formed telemetry frame.
        TelemetryPayload telem;
        std::memcpy(&telem, &packet[4], sizeof(TelemetryPayload));
        publish_sensors(telem);
    }

    void publish_sensors(const TelemetryPayload& telem) {
        auto now = this->get_clock()->now();

        // 1. IMU
        auto imu_msg = sensor_msgs::msg::Imu();
        imu_msg.header.stamp = now;
        imu_msg.header.frame_id = "base_link";
        imu_msg.linear_acceleration.x = telem.imu_ax;
        imu_msg.linear_acceleration.y = telem.imu_ay;
        imu_msg.linear_acceleration.z = telem.imu_az;
        imu_msg.angular_velocity.x = telem.imu_gx;
        imu_msg.angular_velocity.y = telem.imu_gy;
        imu_msg.angular_velocity.z = telem.imu_gz;
        imu_pub_->publish(imu_msg);

        // 2. Publish Mag
        auto mag_msg = sensor_msgs::msg::MagneticField();
        mag_msg.header.stamp = now;
        mag_msg.header.frame_id = "base_link";
        mag_msg.magnetic_field.x = telem.mag_x;
        mag_msg.magnetic_field.y = telem.mag_y;
        mag_msg.magnetic_field.z = telem.mag_z;
        mag_pub_->publish(mag_msg);

        // 3. Publish Pressure
        auto pressure_msg = sensor_msgs::msg::FluidPressure();
        pressure_msg.header.stamp = now;
        pressure_msg.header.frame_id = "pressure_sensor_link";
        pressure_msg.fluid_pressure = telem.pressure_pascal;
        pressure_pub_->publish(pressure_msg);

        // 4. Publish Depth
        auto depth_msg = std_msgs::msg::Float32();
        depth_msg.data = telem.depth_m;
        depth_pub_->publish(depth_msg);

        // 5. Publish Water Temp
        auto temp_msg = std_msgs::msg::Float32();
        temp_msg.data = telem.water_temp_c;
        water_temp_pub_->publish(temp_msg);

        // 6. Publish ESC Telemetry
        auto v_msg = std_msgs::msg::Float32();
        v_msg.data = telem.esc_voltage;
        esc_voltage_pub_->publish(v_msg);

        auto curr_msg = std_msgs::msg::Float32();
        curr_msg.data = telem.esc_current;
        esc_current_pub_->publish(curr_msg);

        auto erpm_msg = std_msgs::msg::Float32MultiArray();
        auto rpm_msg = std_msgs::msg::Float32MultiArray();
        erpm_msg.data.resize(6);
        rpm_msg.data.resize(6);
        for(int i = 0; i < 6; i++) {
            erpm_msg.data[i] = static_cast<float>(telem.esc_erpm[i]);
            rpm_msg.data[i] = static_cast<float>(telem.esc_erpm[i]) / pole_pairs_;
        }
        esc_erpm_pub_->publish(erpm_msg);
        esc_rpm_pub_->publish(rpm_msg);
    }

    void mock_sensor_publish() {
        TelemetryPayload mock_telem;
        // IMU fields zeroed — RealSense D435i provides IMU data now
        mock_telem.imu_ax = 0.0f; mock_telem.imu_ay = 0.0f; mock_telem.imu_az = 0.0f;
        mock_telem.imu_gx = 0.0f; mock_telem.imu_gy = 0.0f; mock_telem.imu_gz = 0.0f;
        mock_telem.mag_x = 25.0f; mock_telem.mag_y = 0.0f; mock_telem.mag_z = -40.0f;
        mock_telem.pressure_pascal = 101325.0f + 4900.0f;
        mock_telem.depth_m = 0.5f;
        mock_telem.water_temp_c = 22.5f;
        mock_telem.esc_voltage = 14.8f;
        mock_telem.esc_current = 2.4f;
        for(int i = 0; i < 6; i++) {
            mock_telem.esc_erpm[i] = 3500;
        }
        mock_telem.esc_temp = 35;
        mock_telem.is_armed = 1;

        publish_sensors(mock_telem);
    }

    void thruster_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() != 6) {
            RCLCPP_WARN(this->get_logger(),
                        "Ignoring /control/thrusters with %zu entries, expected 6.",
                        msg->data.size());
            return;
        }
        std::lock_guard<std::mutex> lock(data_mutex_);
        for (size_t i = 0; i < 6; ++i) {
            thruster_cmds_[i] = msg->data[i];
        }
        last_cmd_time_ = this->now();
        have_cmd_ = true;
    }

    void arm_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (is_armed_ != msg->data) {
            RCLCPP_INFO(this->get_logger(), "ARM command received: %d", msg->data);
        }
        is_armed_ = msg->data;
        last_arm_time_ = this->now();
    }

    void solenoid_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        solenoid_active_ = msg->data;
        RCLCPP_INFO(this->get_logger(), "SOLENOID command received: %s", solenoid_active_ ? "ENERGIZED" : "OFF");
    }

    void tx_heartbeat_loop() {
        // Build packet: Header(0xAA 0xBB) + Size(26B) + MsgID(0x10) + Payload(26B) + Checksum
        // Payload layout:
        //   [0]    : flags byte — bit0 = armed, bit1 = solenoid
        //   [1-24] : 6x float32 motor commands
        //   [25]   : solenoid state (dedicated byte for STM simplicity)
        uint8_t payload[CONTROL_PAYLOAD_SIZE];
        {
            std::lock_guard<std::mutex> lock(data_mutex_);

            // Watchdog. A control stack that has died stops publishing, but
            // this timer keeps running -- so without an explicit staleness
            // check we would retransmit its last command forever and keep the
            // STM32's own 500 ms failsafe fed by frames that no longer mean
            // anything. Fail to neutral and disarmed instead.
            const double timeout = this->get_parameter("command_timeout_sec").as_double();
            bool stale = false;
            if (timeout > 0.0 && have_cmd_) {
                stale = (this->now() - last_cmd_time_).seconds() > timeout;
            } else if (timeout > 0.0 && !have_cmd_) {
                stale = true;   // nothing has ever been commanded
            }

            if (stale) {
                if (!was_stale_) {
                    RCLCPP_ERROR(this->get_logger(),
                                 "No /control/thrusters for %.2fs — sending neutral and disarming.",
                                 timeout);
                    was_stale_ = true;
                }
                std::fill(thruster_cmds_.begin(), thruster_cmds_.end(), 0.0);
                is_armed_ = false;
            } else if (was_stale_) {
                RCLCPP_INFO(this->get_logger(), "Thruster commands resumed.");
                was_stale_ = false;
            }

            uint8_t flags = 0;
            if (is_armed_) flags |= 0x01;
            if (solenoid_active_) flags |= 0x02;
            payload[0] = flags;

            const float elevator_offset =
                static_cast<float>(this->get_parameter("elevator_offset").as_double());
            float cmds_f[6];
            for (size_t i = 0; i < 6; ++i) {
                float t = static_cast<float>(thruster_cmds_[i]);
                if (i == 4) {
                    t += elevator_offset;
                } else if (i == 5) {
                    t -= elevator_offset;
                }

                // Reverse m1, m2, and m5 (0-indexed: indices 1, 2, and 5)
                if (i == 1 || i == 2 || i == 5) {
                    t = -t;
                }
                // The trim offset is applied on top of an already full-scale
                // command, so it can push past the rails. Clamp here: the
                // firmware treats anything wildly out of band as corruption
                // and zeroes it, which would cut the elevator motors dead at
                // exactly the moment they were asked for everything.
                if (!(t >= -1.0f && t <= 1.0f)) {
                    t = std::isfinite(t) ? std::max(-1.0f, std::min(1.0f, t)) : 0.0f;
                }
                cmds_f[i] = t;
            }
            std::memcpy(&payload[1], cmds_f, sizeof(cmds_f));
            payload[CONTROL_PAYLOAD_SIZE - 1] = solenoid_active_ ? 1 : 0;
        }

        uint8_t size = CONTROL_PAYLOAD_SIZE;
        uint8_t msg_id = COMM_MSG_CONTROL;

        std::vector<uint8_t> packet;
        packet.reserve(COMM_FRAME_OVERHEAD + CONTROL_PAYLOAD_SIZE);
        packet.push_back(COMM_SYNC0);
        packet.push_back(COMM_SYNC1);
        packet.push_back(size);
        packet.push_back(msg_id);
        packet.insert(packet.end(), payload, payload + CONTROL_PAYLOAD_SIZE);

        uint8_t checksum = 0;
        for (uint8_t b : packet) {
            checksum += b;
        }
        packet.push_back(checksum);

        if (!use_mock_) {
            if (fd_ != -1) {
                int written = write(fd_, packet.data(), packet.size());
                if (written < 0) {
                    RCLCPP_ERROR(this->get_logger(), "Error sending data to STM32.");
                }
            }
        }
    }

    // Parameters
    std::string port_;
    int baudrate_;
    bool use_mock_;
    double heartbeat_period_;
    int pole_pairs_;

    // Serial
    int fd_;
    std::thread rx_thread_;
    std::atomic<bool> running_;

    // Shared State & Mutex
    std::mutex data_mutex_;
    bool is_armed_;
    bool solenoid_active_ = false;
    std::vector<double> thruster_cmds_;
    rclcpp::Time last_cmd_time_;
    rclcpp::Time last_arm_time_;
    bool have_cmd_ = false;
    bool was_stale_ = false;

    // Publishers
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
    rclcpp::Publisher<sensor_msgs::msg::FluidPressure>::SharedPtr pressure_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr depth_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr water_temp_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr esc_voltage_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr esc_current_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr esc_erpm_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr esc_rpm_pub_;

    // Subscribers
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr thruster_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr solenoid_sub_;

    // Timers
    rclcpp::TimerBase::SharedPtr mock_timer_;
    rclcpp::TimerBase::SharedPtr tx_timer_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<HWBridgeNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
