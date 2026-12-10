#pragma once

#include <cstdint>

// Raw BNO055 outputs. Divide by the scale constants below to get real units.
struct IMU_readings{
    int16_t gyro_x;     // 16 LSB = 1 dps
    int16_t gyro_y;
    int16_t gyro_z;
    int16_t acc_x;      // 100 LSB = 1 m/s^2
    int16_t acc_y;
    int16_t acc_z;
    int16_t heading;    // 16 LSB = 1 deg, 0 to 360 (yaw, relative to power-on in IMU mode)
    int16_t roll;       // 16 LSB = 1 deg
    int16_t pitch;      // 16 LSB = 1 deg
};

namespace IMU_scale {
    constexpr float GYRO_LSB_PER_DPS  = 16.0f;
    constexpr float ACC_LSB_PER_MS2   = 100.0f;
    constexpr float EULER_LSB_PER_DEG = 16.0f;
}

/*
@breif Initialize I2C1 and the BNO055, put it in IMU fusion mode (accel + gyro, no magnetometer)
@param none
@return True if the chip answered with the right ID and was configured, False otherwise
*/
bool IMU_Init(void);

/*
@breif Read Gyro, Accel and Euler angle outputs from IMU in one burst
@param IMU Readings struct to fill out
@return True if read succedded, False if otherwise
*/
bool IMU_Read(IMU_readings &out);

/*
@breif Read the CALIB_STAT register (0x35)
@param calib byte to fill: bits 7-6 SYS, 5-4 GYR, 3-2 ACC, 1-0 MAG (3 = fully calibrated)
@return True if read succedded, False if otherwise
*/
bool IMU_ReadCalibration(uint8_t &calib);