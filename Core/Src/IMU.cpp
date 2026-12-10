#include "IMU.hpp"
#include "i2c1.h"
#include "FreeRTOS.h"
#include "task.h"

namespace IMU {
    // I2C address (COM3 pin low = 0x28, high = 0x29)
    constexpr uint8_t ADDRESS        = 0x28;

    // Registers (page 0)
    constexpr uint8_t CHIP_ID        = 0x00;
    constexpr uint8_t PAGE_ID        = 0x07;
    constexpr uint8_t ACC_DATA_X_LSB = 0x08;   // start of burst: ACC 0x08, MAG 0x0E, GYR 0x14, EUL 0x1A
    constexpr uint8_t CALIB_STAT     = 0x35;
    constexpr uint8_t UNIT_SEL       = 0x3B;
    constexpr uint8_t OPR_MODE       = 0x3D;
    constexpr uint8_t PWR_MODE       = 0x3E;
    constexpr uint8_t SYS_TRIGGER    = 0x3F;

    // Values
    constexpr uint8_t CHIP_ID_VALUE  = 0xA0;
    constexpr uint8_t MODE_CONFIG    = 0x00;
    constexpr uint8_t MODE_IMU       = 0x08;   // accel + gyro fusion, relative heading
    constexpr uint8_t PWR_NORMAL     = 0x00;
    constexpr uint8_t RST_SYS        = 0x20;
    constexpr uint8_t UNITS_DEFAULT  = 0x00;   // m/s^2, dps, degrees, Celsius, Windows orientation

    // Bytes in one burst from 0x08 through 0x1F (acc 6 + mag 6 + gyro 6 + euler 6)
    constexpr uint16_t BURST_LEN     = 24;
}

static bool IMU_Write(uint8_t reg, uint8_t value){
    return I2C1_WriteRegister(IMU::ADDRESS, reg, value);
}

static bool IMU_CheckID(void){
    uint8_t id = 0;
    // Try a few times, the chip can be slow to answer right after boot
    for (int i = 0; i < 5; i++){
        if (I2C1_ReadRegister(IMU::ADDRESS, IMU::CHIP_ID, &id, 1) && id == IMU::CHIP_ID_VALUE){
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

static int16_t to_int16(const uint8_t *buf){
    // BNO055 is little endian: LSB first, then MSB
    return (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
}

bool IMU_Init(void){
    I2C1_Init();

    // Power on reset to normal mode takes 650 ms
    vTaskDelay(pdMS_TO_TICKS(650));

    if (!IMU_CheckID()) return false;

    // Must be in CONFIG mode to change settings (any mode -> config takes 19 ms)
    if (!IMU_Write(IMU::OPR_MODE, IMU::MODE_CONFIG)) return false;
    vTaskDelay(pdMS_TO_TICKS(25));

    // Software reset so we always start from a known state
    IMU_Write(IMU::SYS_TRIGGER, IMU::RST_SYS);   // chip may not ACK cleanly while resetting
    vTaskDelay(pdMS_TO_TICKS(650));
    if (!IMU_CheckID()) return false;

    if (!IMU_Write(IMU::PWR_MODE, IMU::PWR_NORMAL)) return false;
    vTaskDelay(pdMS_TO_TICKS(10));

    if (!IMU_Write(IMU::PAGE_ID, 0x00)) return false;
    if (!IMU_Write(IMU::UNIT_SEL, IMU::UNITS_DEFAULT)) return false;
    if (!IMU_Write(IMU::SYS_TRIGGER, 0x00)) return false;   // internal oscillator
    vTaskDelay(pdMS_TO_TICKS(10));

    // CONFIG -> IMU fusion mode takes 7 ms
    if (!IMU_Write(IMU::OPR_MODE, IMU::MODE_IMU)) return false;
    vTaskDelay(pdMS_TO_TICKS(20));

    return true;
}

bool IMU_Read(IMU_readings &out){
    uint8_t buf[IMU::BURST_LEN];

    if (!I2C1_ReadRegister(IMU::ADDRESS, IMU::ACC_DATA_X_LSB, buf, IMU::BURST_LEN)){
        return false;
    }

    // buf[0..5]   accel X, Y, Z
    // buf[6..11]  mag (unused in IMU mode)
    // buf[12..17] gyro X, Y, Z
    // buf[18..23] heading, roll, pitch
    out.acc_x   = to_int16(&buf[0]);
    out.acc_y   = to_int16(&buf[2]);
    out.acc_z   = to_int16(&buf[4]);
    out.gyro_x  = to_int16(&buf[12]);
    out.gyro_y  = to_int16(&buf[14]);
    out.gyro_z  = to_int16(&buf[16]);
    out.heading = to_int16(&buf[18]);
    out.roll    = to_int16(&buf[20]);
    out.pitch   = to_int16(&buf[22]);

    return true;
}

bool IMU_ReadCalibration(uint8_t &calib){
    return I2C1_ReadRegister(IMU::ADDRESS, IMU::CALIB_STAT, &calib, 1);
}