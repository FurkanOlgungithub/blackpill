/**
  * @file           : mpu9250.h
  * @brief          : Single MPU9250 IMU Driver Header
  * @author         : Antigravity / AUV Team
  ******************************************************************************
  */

#ifndef __MPU9250_H
#define __MPU9250_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float accel[3]; // [ax, ay, az] in g
    float gyro[3];  // [gx, gy, gz] in deg/s
    float mag[3];   // [mx, my, mz] in uT
    bool is_initialized;
} MPU9250_t;

extern MPU9250_t g_imu;

/**
  * @brief Initializes MPU9250 IMU sensor via SPI.
  */
void MPU9250_Init(void);

/**
  * @brief Reads Accel, Gyro, and Mag data from MPU9250 sensor via SPI.
  * @param accel Output array for accel data [ax, ay, az]
  * @param gyro Output array for gyro data [gx, gy, gz]
  * @param mag Output array for mag data [mx, my, mz]
  */
void MPU9250_ReadAll(float *accel, float *gyro, float *mag);

#ifdef __cplusplus
}
#endif

#endif /* __MPU9250_H */
