#include "IMU.hpp"
#include "i2c1.h"
#include "FreeRTOS.h"
#include "task.h"

namespace IMU {
    const uint8_t ADDRESS = 0x28;
    const uint8_t CHIP_ID = 0x00;
    const uint8_t CHIP_ID_VALUE = 0xA0;
}

bool IMU_Init(void){
    vTaskDelay(650);
    uint IMU.ADDRESS;
    IMU
}

bool IMU_Read(IMU_readings &out){
    return false;
}