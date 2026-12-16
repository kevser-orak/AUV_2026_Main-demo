//=============================================================================================
// madgwick.h
//=============================================================================================
// Ported from Madgwick's IMU and AHRS algorithms to C for STM32.
//=============================================================================================
#ifndef MADGWICK_H
#define MADGWICK_H

#include <math.h>
#include <stdint.h>

typedef struct {
    float q0, q1, q2, q3; // quaternion of sensor frame relative to auxiliary frame
    float beta;           // algorithm gain
    float invSampleFreq;
    
    // Euler angles in degrees
    float roll, pitch, yaw;
} Madgwick_t;

// Initialize the filter
void Madgwick_Init(Madgwick_t *filter, float sampleFrequency, float beta);

// Update IMU (6-DOF)
void Madgwick_UpdateIMU(Madgwick_t *filter, float gx, float gy, float gz, float ax, float ay, float az);

// Compute Euler angles from Quaternions
void Madgwick_ComputeAngles(Madgwick_t *filter);

#endif
