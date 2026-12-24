#ifndef	__I2C_MPU6050_H
#define	__I2C_MPU6050_H

#include "stm32f10x.h"

/* Raw 6-axis data (LSB) */
typedef struct
{
    int16_t GyroX;
    int16_t GyroY;
    int16_t GyroZ;

    int16_t AccX;
    int16_t AccY;
    int16_t AccZ;
} MPU6050_Info;

void I2C_MPU6050_Init(void);

uint8_t MPU6050_GetID(void);

void MPU6050_GetData(MPU6050_Info* Data);

#endif	//!__I2C_MPU6050_H

