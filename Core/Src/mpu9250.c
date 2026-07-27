/**
  * @file           : mpu9250.c
  * @brief          : Production MPU9250/MPU9255 IMU Driver Implementation (SPI)
  * @author         : Antigravity / AUV Team
  ******************************************************************************
  */

#include "mpu9250.h"

MPU9250_t g_imu = { .is_initialized = false };

extern SPI_HandleTypeDef hspi1;

#define MPU_CS_LOW()  HAL_GPIO_WritePin(MPU1_CS_GPIO_Port, MPU1_CS_Pin, GPIO_PIN_RESET)
#define MPU_CS_HIGH() HAL_GPIO_WritePin(MPU1_CS_GPIO_Port, MPU1_CS_Pin, GPIO_PIN_SET)

static void WriteReg(uint8_t reg, uint8_t data) {
    uint8_t txData[2];
    txData[0] = reg & 0x7F; // Write operation: MSB = 0
    txData[1] = data;
    
    MPU_CS_LOW();
    HAL_SPI_Transmit(&hspi1, txData, 2, 10);
    MPU_CS_HIGH();
}

static void ReadRegs(uint8_t reg, uint8_t *data, uint16_t len) {
    uint8_t tx = reg | 0x80; // Read operation: MSB = 1
    
    MPU_CS_LOW();
    HAL_SPI_Transmit(&hspi1, &tx, 1, 10);      // Send register address
    HAL_SPI_Receive(&hspi1, data, len, 10);    // Read data
    MPU_CS_HIGH();
}

static void WriteAK8963(uint8_t reg, uint8_t data) {
    WriteReg(0x31, 0x0C); // MPU_I2C_SLV4_ADDR = AK8963 (0x0C)
    WriteReg(0x32, reg);  // MPU_I2C_SLV4_REG
    WriteReg(0x33, data); // MPU_I2C_SLV4_DO
    WriteReg(0x34, 0x80); // Enable SLV4
    HAL_Delay(10);
}

void MPU9250_Init(void) {
    g_imu.is_initialized = false;
    
    MPU_CS_HIGH();
    HAL_Delay(100); 

    uint8_t who_am_i = 0;
    ReadRegs(0x75, &who_am_i, 1);
    
    if (who_am_i != 0x71 && who_am_i != 0x73) {
        return; // Device not found, abort.
    }

    WriteReg(0x6B, 0x80); // Reset
    HAL_Delay(50);
    WriteReg(0x6B, 0x01); // Auto select clock
    HAL_Delay(10);
    
    WriteReg(0x1C, 0x00); // Accel: +-2g
    WriteReg(0x1B, 0x00); // Gyro: +-250dps
    
    // Enable I2C Master mode for Magnetometer
    WriteReg(0x6A, 0x20); // USER_CTRL: Enable I2C_MST
    WriteReg(0x24, 0x0D); // I2C_MST_CTRL: I2C clock 400kHz
    
    // Init AK8963
    WriteAK8963(0x0A, 0x00); // Power down AK8963
    HAL_Delay(10);
    WriteAK8963(0x0A, 0x16); // Continuous mode 2 (100Hz), 16-bit
    HAL_Delay(10);
    
    // Configure I2C Slave 0 to continuously read from AK8963 (HXL to ST2 = 7 bytes)
    WriteReg(0x25, 0x0C | 0x80); // I2C_SLV0_ADDR: AK8963 + Read
    WriteReg(0x26, 0x03);        // I2C_SLV0_REG: Start from HXL (0x03)
    WriteReg(0x27, 0x80 | 7);    // Enable reading 7 bytes
    
    g_imu.is_initialized = true;
}

void MPU9250_ReadAll(float* accel, float* gyro, float* mag) {
    if (accel == NULL || gyro == NULL || mag == NULL) return;
    
    if (!g_imu.is_initialized) {
        accel[0] = -999.0f; 
        accel[1] = -999.0f;
        accel[2] = -999.0f;
        return;
    }

    uint8_t who_am_i = 0;
    ReadRegs(0x75, &who_am_i, 1);
    if (who_am_i == 0x00 || who_am_i == 0xFF) {
        accel[0] = -111.0f; // Error
        accel[1] = (float)who_am_i;
        return;
    }
    mag[0] = (float)who_am_i;

    uint8_t rxData[21] = {0};
    ReadRegs(0x3B, rxData, 21); // Read Accel, Temp, Gyro, and Mag (EXT_SENS_DATA)
    
    int16_t ax = (rxData[0] << 8) | rxData[1];
    int16_t ay = (rxData[2] << 8) | rxData[3];
    int16_t az = (rxData[4] << 8) | rxData[5];
    
    int16_t gx = (rxData[8] << 8) | rxData[9];
    int16_t gy = (rxData[10] << 8) | rxData[11];
    int16_t gz = (rxData[12] << 8) | rxData[13];
    
    // Mag data is Little Endian (EXT_SENS_DATA_00 to _06 -> rxData[14] to [20])
    int16_t mx = (rxData[15] << 8) | rxData[14];
    int16_t my = (rxData[17] << 8) | rxData[16];
    int16_t mz = (rxData[19] << 8) | rxData[18];
    uint8_t st2 = rxData[20];
    
    if (!(st2 & 0x08)) { // Check magnetic sensor overflow
        mag[0] = mx * 0.15f; // ~0.15 uT/LSB
        mag[1] = my * 0.15f;
        mag[2] = mz * 0.15f;
    } else {
        mag[0] = -888.0f; // Overflow error code
    }
    
    accel[0] = ax * (2.0f / 32768.0f);
    accel[1] = ay * (2.0f / 32768.0f);
    accel[2] = az * (2.0f / 32768.0f);
    
    gyro[0] = gx * (250.0f / 32768.0f);
    gyro[1] = gy * (250.0f / 32768.0f);
    gyro[2] = gz * (250.0f / 32768.0f);
}
