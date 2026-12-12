#include "BMP180.h"
#include "math.h"
#include "stm32f4xx_hal.h"

/* ---------------- I2C ADDRESS ---------------- */
#define BMP180_ADDR (0x77 << 1)
#define EEPROM_ADDR 0xAA

/* ---------------- CALIBRATION DATA ---------------- */
uint8_t calib[22];

short AC1, AC2, AC3, B1, B2, MB, MC, MD;
unsigned short AC4, AC5, AC6;

/* ---------------- RAW VALUES ---------------- */
long UT, UP;
uint8_t dataT[2], dataP[3];

/* ---------------- INTERNAL CALC VARS ---------------- */
long X1, X2, X3, B3, B5, B6, Press;
unsigned long B4, B7;

/* ---------------- OUTPUT STRUCT ---------------- */
BMP180Sensor_t BMP180;

/* IMPORTANT: use STM32 I2C handle from main */
extern I2C_HandleTypeDef hi2c1;

/* ---------------- INIT ---------------- */
void BMP180_init(void)
{
    uint8_t reg = 0xAA;

    HAL_I2C_Mem_Read(&hi2c1, BMP180_ADDR, reg, 1, calib, 22, 1000);

    AC1 = (calib[0] << 8) | calib[1];
    AC2 = (calib[2] << 8) | calib[3];
    AC3 = (calib[4] << 8) | calib[5];
    AC4 = (calib[6] << 8) | calib[7];
    AC5 = (calib[8] << 8) | calib[9];
    AC6 = (calib[10] << 8) | calib[11];
    B1  = (calib[12] << 8) | calib[13];
    B2  = (calib[14] << 8) | calib[15];
    MB  = (calib[16] << 8) | calib[17];
    MC  = (calib[18] << 8) | calib[19];
    MD  = (calib[20] << 8) | calib[21];
}

/* ---------------- UPDATE ---------------- */
void update_BMP180(OSS oss)
{
    uint8_t os = (uint8_t)oss;

    /* ---------- TEMPERATURE ---------- */
    uint8_t cmd = 0x2E;
    HAL_I2C_Mem_Write(&hi2c1, BMP180_ADDR, 0xF4, 1, &cmd, 1, 1000);
    HAL_Delay(5);

    HAL_I2C_Mem_Read(&hi2c1, BMP180_ADDR, 0xF6, 1, dataT, 2, 1000);
    UT = (dataT[0] << 8) | dataT[1];

    /* ---------- PRESSURE ---------- */
    cmd = 0x34 + (os << 6);
    HAL_I2C_Mem_Write(&hi2c1, BMP180_ADDR, 0xF4, 1, &cmd, 1, 1000);

    switch (oss)
    {
        case OSS0: HAL_Delay(5);  break;
        case OSS1: HAL_Delay(8);  break;
        case OSS2: HAL_Delay(14); break;
        case OSS3: HAL_Delay(26); break;
    }

    HAL_I2C_Mem_Read(&hi2c1, BMP180_ADDR, 0xF6, 1, dataP, 3, 1000);
    UP = (((long)dataP[0] << 16) | ((long)dataP[1] << 8) | dataP[2]) >> (8 - os);

    /* ---------- TEMPERATURE CALC ---------- */
    X1 = ((UT - AC6) * AC5) >> 15;
    X2 = (MC << 11) / (X1 + MD);
    B5 = X1 + X2;

    BMP180.temperature = ((B5 + 8) >> 4) / 10.0f;

    /* ---------- PRESSURE CALC ---------- */
    B6 = B5 - 4000;
    X1 = (B2 * ((B6 * B6) >> 12)) >> 11;
    X2 = (AC2 * B6) >> 11;
    X3 = X1 + X2;

    B3 = (((AC1 * 4 + X3) << os) + 2) >> 2;

    X1 = (AC3 * B6) >> 13;
    X2 = (B1 * ((B6 * B6) >> 12)) >> 16;
    X3 = ((X1 + X2) + 2) >> 2;

    B4 = (AC4 * (unsigned long)(X3 + 32768)) >> 15;

    B7 = ((unsigned long)UP - B3) * (50000 >> os);

    if (B7 < 0x80000000)
        Press = (B7 * 2) / B4;
    else
        Press = (B7 / B4) * 2;

    X1 = (Press >> 8) * (Press >> 8);
    X1 = (X1 * 3038) >> 16;
    X2 = (-7357 * Press) >> 16;

    Press = Press + ((X1 + X2 + 3791) >> 4);

    BMP180.pressure = Press;
}

/* ---------------- GETTERS ---------------- */
float get_temperature(void)
{
    return BMP180.temperature;
}

float get_pressure(void)
{
    return BMP180.pressure;
}
