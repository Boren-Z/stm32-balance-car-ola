#ifndef	__COMPLEMENTARYFILTER_H
#define	__COMPLEMENTARYFILTER_H

#include "stm32f10x.h"
#include "I2C_MPU6050.h"


#define GYRO_SENSITIVITY    (2000.0f / 32768.0f)    // deg/s per LSB
#define ACCEL_SENSITIVITY   (2.0f   / 32768.0f)     // g per LSB
#define ARLFA               0.99f                   // Gyro weight
#define COMPLEMENTARY_DT    0.005f                  // s

typedef struct
{
    float Pitch;     // deg
    float PitchDot;  // rad/s

    float YawDot;    // rad/s
} IMU_Feedback_t;


void ComplementaryFilter_Init(void);

void ComplementaryFilter_Update(void);

void ComplementaryFilter_GetFeedBack(IMU_Feedback_t* output);

uint8_t ComplementaryFilter_SetAlpha(float alpha);

void ComplementaryFilter_SetRecalibAllowed(uint8_t allowed);


#endif

