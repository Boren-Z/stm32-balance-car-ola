#include "stm32f10x.h"
#include "ComplementaryFilter.h"
#include "I2C_MPU6050.h"
#include <math.h>


#define CALIB_SAMPLES       200     // 1 s still window
#define CALIB_FALLBACK      600     // 3 s boot fallback
#define STILL_BAND_LSB      (int16_t)(3.0f / GYRO_SENSITIVITY)   // 3 deg/s peak-to-peak

/* ============================================================
 * VAR_INPUT:
 *   Raw_Data.GyroX / GyroZ / AccY / AccZ
 *
 * VAR_OUTPUT:
 *   Output.Pitch     deg, positive = forward
 *   Output.PitchDot  rad/s
 *   Output.YawDot    rad/s
 *
 * VAR:
 *   Gyro_OffsetX / Z  Gyro bias
 *   Win_* / Boot_*    Bias estimation
 * ============================================================ */

static MPU6050_Info Raw_Data;

static IMU_Feedback_t Output;
static uint8_t  Calibrated     = 0;
static uint8_t  Recalib_Allowed = 1;
static uint16_t Win_Count = 0;
static int32_t  Win_SumX  = 0, Win_SumZ = 0;
static int16_t  Win_MinX  = 0, Win_MaxX = 0;
static int16_t  Win_MinZ  = 0, Win_MaxZ = 0;
static float    Win_StartAcc = 0.0f;    
static uint16_t Boot_Count = 0;
static int32_t  Boot_SumX  = 0, Boot_SumZ = 0;
static int16_t  Gyro_OffsetX = 0;
static int16_t  Gyro_OffsetZ = 0;


/**
  * @brief  [Feedback] Pitch from the accelerometer.
  * @param  None
  * @retval Pitch (deg)
  */
static float Filter_ACCL(void)
{
    float accY = Raw_Data.AccY * ACCEL_SENSITIVITY;
    float accZ = Raw_Data.AccZ * ACCEL_SENSITIVITY;
    return atan2f(accY, accZ) * (180.0f / 3.1415926f);
}

/**
  * @brief  [Feedback] Pitch after one gyro integration step.
  * @param  None
  * @retval Pitch (deg)
  */
static float Filter_Gyro(void)
{
    float gyroX = Raw_Data.GyroX * GYRO_SENSITIVITY;
    float pitch_gyro = Output.Pitch + gyroX * COMPLEMENTARY_DT;
    return pitch_gyro;
}

static float Alpha = ARLFA;

/**
  * @brief  [Feedback] Set the filter coefficient.
  * @param  alpha: 0.9..0.999
  * @retval 1 = done, 0 = out of range
  */
uint8_t ComplementaryFilter_SetAlpha(float alpha)
{
    if(alpha < 0.9f || alpha > 0.999f) return 0;
    Alpha = alpha;
    return 1;
}

/**
  * @brief  [Feedback] Complementary filter step.
  * @param  None
  * @retval Pitch (deg)
  */
static float Filter_Update(void)
{
    return Alpha * Filter_Gyro() + (1 - Alpha) * Filter_ACCL();
}

/**
  * @brief  [Feedback] Clear the outputs.
  * @param  None
  * @retval None
  */
void ComplementaryFilter_Init(void)
{
    Output.Pitch = 0;
    Output.PitchDot = 0;
    Output.YawDot = 0;
}


/**
  * @brief  [Feedback] Allow background bias refresh (motors off only).
  * @param  allowed: 1 = allow
  * @retval None
  */
void ComplementaryFilter_SetRecalibAllowed(uint8_t allowed)
{
    Recalib_Allowed = allowed;
}

/**
  * @brief  [Feedback] Restart the still window.
  * @param  None
  * @retval None
  */
static void Win_Reset(void)
{
    Win_Count = 0;
    Win_SumX  = 0;
    Win_SumZ  = 0;
}

/**
  * @brief  [Feedback] Feed one sample into the still window.
  * @param  gx: raw gyro X
  * @param  gz: raw gyro Z
  * @retval 1 = bias updated, 0 = not yet
  */
static uint8_t Win_Feed(int16_t gx, int16_t gz)
{
    if(Win_Count == 0) { Win_MinX = gx; Win_MaxX = gx; Win_MinZ = gz; Win_MaxZ = gz; Win_StartAcc = Filter_ACCL(); }
    if(gx < Win_MinX) Win_MinX = gx;
    if(gx > Win_MaxX) Win_MaxX = gx;
    if(gz < Win_MinZ) Win_MinZ = gz;
    if(gz > Win_MaxZ) Win_MaxZ = gz;
    // Pitfall: checking only X stored hand-turning as yaw bias, the car spun while balancing
    if(Win_MaxX - Win_MinX > STILL_BAND_LSB || Win_MaxZ - Win_MinZ > STILL_BAND_LSB)
    {
        Win_Reset();
        return 0;
    }
    Win_SumX += gx;
    Win_SumZ += gz;
    if(++Win_Count < CALIB_SAMPLES) return 0;

    // Pitfall: slow steady rotation passed the peak-to-peak check and became bias
    float acc_change = Filter_ACCL() - Win_StartAcc;
    if(acc_change > 1.0f || acc_change < -1.0f)
    {
        Win_Reset();
        return 0;
    }
    Gyro_OffsetX = (int16_t)(Win_SumX / CALIB_SAMPLES);
    Gyro_OffsetZ = (int16_t)(Win_SumZ / CALIB_SAMPLES);
    Win_Reset();
    return 1;
}

/**
  * @brief  [Feedback] Filter step, every 5 ms. Accelerometer only until calibrated.
  * @param  None
  * @retval None
  */
void ComplementaryFilter_Update(void)
{
    MPU6050_GetData(&Raw_Data);

    if(!Calibrated)
    {
        Boot_SumX += Raw_Data.GyroX;
        Boot_SumZ += Raw_Data.GyroZ;
        Boot_Count++;
        if(Win_Feed(Raw_Data.GyroX, Raw_Data.GyroZ))
        {
            Calibrated = 1;
        }
        else if(Boot_Count >= CALIB_FALLBACK)
        {
            Gyro_OffsetX = (int16_t)(Boot_SumX / Boot_Count);
            Gyro_OffsetZ = (int16_t)(Boot_SumZ / Boot_Count);
            Calibrated = 1;
            Win_Reset();
        }
        Output.Pitch    = Filter_ACCL();
        Output.PitchDot = 0;
        Output.YawDot   = 0;
        return;
    }

    if(Recalib_Allowed)
        Win_Feed(Raw_Data.GyroX, Raw_Data.GyroZ);
    else
        Win_Reset();

    Raw_Data.GyroX -= Gyro_OffsetX;
    Raw_Data.GyroZ -= Gyro_OffsetZ;
    Output.Pitch    = Filter_Update();
    Output.PitchDot = Raw_Data.GyroX * GYRO_SENSITIVITY * (3.1415926f / 180.0f);
    Output.YawDot   = Raw_Data.GyroZ * GYRO_SENSITIVITY * (3.1415926f / 180.0f);
}

/**
  * @brief  [Feedback] Latest IMU feedback.
  * @param  output: output
  * @retval None
  */
void ComplementaryFilter_GetFeedBack(IMU_Feedback_t* output)
{
    *output = Output;
}

