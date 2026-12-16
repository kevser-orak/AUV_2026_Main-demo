#include "control.h"
#include "madgwick.h"
#include "dshot.h"
#include "main.h"
#include "odometry.h"
#include <stdio.h> // sprintf için

float test_throttle = 48.0f; // USB'den değiştirilebilir test hızı
extern TIM_HandleTypeDef htim1; // Servos

PID_Controller pidRoll, pidPitch, pidYaw, pidDepth, pidVel;

// Hedef Quaternion (q_ref), varsayılan olarak düz (1,0,0,0)
float q_ref[4] = {1.0f, 0.0f, 0.0f, 0.0f};
float target_depth = 0.0f;
float target_velocity = 0.0f; // DShot motor hedef hızı

void PID_Init(PID_Controller *pid, float kp, float ki, float kd, float maxOut, float maxInt) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->prevError = 0.0f;
    pid->maxOutput = maxOut;
    pid->maxIntegral = maxInt;
}

float PID_Update(PID_Controller *pid, float error, float dt) {
    // Deadband - Mekanik boşluk ve gürültü filtresi
    if (fabsf(error) < 0.01f) error = 0.0f;

    pid->integral += error * dt;
    
    // Anti-windup (İntegral Yığılması Önleme)
    if (pid->integral > pid->maxIntegral) pid->integral = pid->maxIntegral;
    else if (pid->integral < -pid->maxIntegral) pid->integral = -pid->maxIntegral;

    float derivative = (error - pid->prevError) / dt;
    pid->prevError = error;

    float output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);
    
    if (output > pid->maxOutput) output = pid->maxOutput;
    else if (output < -pid->maxOutput) output = -pid->maxOutput;

    return output;
}

// Quaternion Çarpımı: q_res = q1 * q2
void Quat_Multiply(float *q1, float *q2, float *q_res) {
    q_res[0] = q1[0]*q2[0] - q1[1]*q2[1] - q1[2]*q2[2] - q1[3]*q2[3];
    q_res[1] = q1[0]*q2[1] + q1[1]*q2[0] + q1[2]*q2[3] - q1[3]*q2[2];
    q_res[2] = q1[0]*q2[2] - q1[1]*q2[3] + q1[2]*q2[0] + q1[3]*q2[1];
    q_res[3] = q1[0]*q2[3] + q1[1]*q2[2] - q1[2]*q2[1] + q1[3]*q2[0];
}

void Control_Update(float dt) {
    // Motor dönmesi için gereken minimum gücü %1.3 civarına (75) çıkarıyoruz. 55 çok zayıf geldi.
    // 48 = %0, 2047 = %100 -> (75-48)/2000 = %1.3 güç.
    extern void DSHOT_Set_Targets(uint16_t left, uint16_t right);
    DSHOT_Set_Targets((uint16_t)test_throttle, (uint16_t)test_throttle);

    // 3. Telemetri gönderimi (USB Terminalden çalıştığını görmek için)
    static uint8_t tlm_div = 0;
    if (++tlm_div >= 10) { // Saniyede 5 kere yazdır (10 * 20ms = 200ms)
        tlm_div = 0;
        char tx_buf[128];
        extern volatile uint32_t dshot_erpm_left;
        extern volatile uint32_t dshot_erpm_right;
        extern volatile uint8_t dshot_telemetry_errors;
        int len = sprintf(tx_buf, "Target: %.0f | eRPM L: %lu | eRPM R: %lu | Err: %u\r\n", 
                          test_throttle, dshot_erpm_left, dshot_erpm_right, dshot_telemetry_errors);
        extern uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len);
        CDC_Transmit_FS((uint8_t*)tx_buf, len);
    }

    return; // Uçuş PID kodlarını test süresince devre dışı bırak
    // === END SABİT TEST MODU ===

    // 1. Dördey Yönelim Hatası: q_err = q_ref * q_curr^-1
    // q_curr^-1 = [q0, -q1, -q2, -q3] 
    float q_curr_inv[4] = {q0, -q1, -q2, -q3};
    float q_err[4];
    Quat_Multiply(q_ref, q_curr_inv, q_err);

    // 2. Açısal Hata Vektörü (Axis-Angle formülü)
    float ex = 0.0f, ey = 0.0f, ez = 0.0f;
    float qv_norm = sqrtf(q_err[1]*q_err[1] + q_err[2]*q_err[2] + q_err[3]*q_err[3]);
    if (qv_norm > 1e-5f) {
        float angle = 2.0f * atan2f(qv_norm, q_err[0]);
        ex = angle * (q_err[1] / qv_norm);
        ey = angle * (q_err[2] / qv_norm);
        ez = angle * (q_err[3] / qv_norm);
    }

    // 3. PID (Roll, Pitch, Yaw) İstenen Açısal Hız (w_des) Çıktıları
    float w_x = PID_Update(&pidRoll, ex, dt);
    float w_y = PID_Update(&pidPitch, ey, dt);
    float w_z = PID_Update(&pidYaw, ez, dt);

    // 4. Derinlik Kontrol Çıktısı (Şimdilik mock değer üzerinden, asıl basınç değeri eklenecek)
    float current_depth = 0.0f; // TODO: Dahili basınç eklendiğinde buraya yazılacak
    float depth_out = PID_Update(&pidDepth, target_depth - current_depth, dt);

    // 5. Control Allocation (Dümen Dağıtımı ve Derinlik Entegrasyonu)
    // '+' konfigürasyonuna göre düzeltilmiş kanat atamaları:
    // Dikey kanatlar (Up/Down) -> YAW (w_z) ve ROLL (w_x) kontrol eder.
    float d_up    =  w_x + w_z;
    float d_down  =  w_x - w_z;
    
    // Yatay kanatlar (Right/Left) -> PITCH (w_y), ROLL (w_x) ve DEPTH (depth_out) kontrol eder.
    float d_right =  w_x + w_y - depth_out;
    float d_left  =  w_x - w_y - depth_out;

    // Açıları PWM sürelerine (1000 - 2000 mikrosaniye) çevirme
    // 0 derece = 1500 us, +-45 derece = +-500 us -> Çarpan: ~11.11
    float s_up = 1500.0f + (d_up * 11.11f);
    float s_down = 1500.0f + (d_down * 11.11f);
    float s_right = 1500.0f + (d_right * 11.11f);
    float s_left = 1500.0f + (d_left * 11.11f);

    #define CONSTRAIN_PWM(x) ((x) > 2000 ? 2000 : ((x) < 1000 ? 1000 : (x)))
    
    // Timer Compare (PWM) yazma işlemleri
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)CONSTRAIN_PWM(s_up));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)CONSTRAIN_PWM(s_right));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint32_t)CONSTRAIN_PWM(s_down));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, (uint32_t)CONSTRAIN_PWM(s_left));
    
    // 6. DShot300 İtici Motor Çıktısı (Thrust Allocation)
    // target_velocity global değişkenden okunur (mission.c tarafından ayarlanır)
    float vel_err = target_velocity - estimated_velocity; // Gerçek hız hatası formülü
    float base_thrust = PID_Update(&pidVel, vel_err, dt);
    
    // İtki kazancı (Dönüşlerde ek itki)
    float w_norm = sqrtf(w_x*w_x + w_y*w_y + w_z*w_z);
    float total_thrust = base_thrust + w_norm * 0.05f; // K_itki güvenli bir katsayıya (0.05) çekildi
    
    uint16_t motor_val = 0;
    if (total_thrust > 0.05f) {
        motor_val = 48 + (uint16_t)(total_thrust * 1000.0f); // 48: min dönüş, 2047: max
        if (motor_val > 2047) motor_val = 2047;
    }
    
    DSHOT_Write(motor_val, motor_val);
}
