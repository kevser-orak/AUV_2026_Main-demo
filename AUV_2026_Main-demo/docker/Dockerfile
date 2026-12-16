FROM isaac_ros_dev-aarch64:latest

# Prevent interactive prompts during apt-get
ENV DEBIAN_FRONTEND=noninteractive

# Fix GPG keys
RUN apt-key adv --keyserver keyserver.ubuntu.com --recv-keys F42ED6FBAB17C654 58F4DA023E691207 65ADECD7A7039392 || \
    apt-key adv --keyserver hkp://keyserver.ubuntu.com:80 --recv-keys F42ED6FBAB17C654 58F4DA023E691207 65ADECD7A7039392 || true

# Install system dependencies
RUN apt-get update --allow-insecure-repositories || true
RUN apt-get install -y --allow-unauthenticated \
    libusb-1.0-0 \
    libudev1 \
    && rm -rf /var/lib/apt/lists/*

# Add Intel RealSense repository and install tools
# We use apt-key directly as recommended for Jetson/ARM to prevent GPG errors
# RUN apt-key adv --keyserver keyserver.ubuntu.com --recv-key FB0B24895113F120 || \
#     apt-key adv --keyserver hkp://keyserver.ubuntu.com:80 --recv-key FB0B24895113F120 && \
#     echo "deb https://librealsense.intel.com/Debian/apt-repo focal main" > /etc/apt/sources.list.d/librealsense.list && \
#     apt-get update && apt-get install -y librealsense2-utils python3-pyrealsense2 && \
#     rm -rf /var/lib/apt/lists/*

# Install python dependencies
RUN pip3 install \
    pyserial \
    numpy \
    scipy \
    pyrealsense2

# Set working directory
WORKDIR /workspace

# Add ROS2 source script to bashrc for interactive bash sessions
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc
RUN echo "if [ -f /workspace/ros2_ws/install/setup.bash ]; then source /workspace/ros2_ws/install/setup.bash; fi" >> /root/.bashrc

CMD ["bash"]
