#pragma once 

#include <cstdint>

struct IMU_readings{
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    int16_t acc_x;
    int16_t acc_y;
    int16_t acc_z;
};

/*
@breif Initialize IMU and return if valid
@param none
@return bool
*/
bool IMU_Init(void);

/*
@breif Read Gyro and Accel outputs from IMU
@param IMU Readings struct to fill out
@return True if read succedded, False if otherwise
*/
bool IMU_Read(IMU_readings &out);



