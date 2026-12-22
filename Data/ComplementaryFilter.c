#include "stm32f10x.h"
#include "ComplementaryFilter.h"
#include "I2C_MPU6050.h"
#include <math.h>


#define CALIB_SAMPLES       200 
#define CALIB_FALLBACK      600  
#define STILL_BAND_LSB      (int16_t)(3.0f / GYRO_SENSITIVITY) 

/* ============================================================
 * VAR_INPUT：
 *   Raw_Data.GyroX
 *   Raw_Data.AccY
 *   Raw_Data.AccZ
 *
 * VAR_OUTPUT ：
 *   Pitch           → 当前俯仰角，正值=前倾，负值=后仰
 *
 * VAR：
 *   Raw_Data
 *   pitch_prev
 * ============================================================ */

static MPU6050_Info Raw_Data;   // VAR：内部数据缓存，不暴露给上层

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


static float Filter_ACCL(void)
{
    float accY = Raw_Data.AccY * ACCEL_SENSITIVITY;
    float accZ = Raw_Data.AccZ * ACCEL_SENSITIVITY;
    return atan2f(accY, accZ) * (180.0f / 3.1415926f);
}

static float Filter_Gyro(void)
{
    float gyroX = Raw_Data.GyroX * GYRO_SENSITIVITY;
    float pitch_gyro = Output.Pitch + gyroX * COMPLEMENTARY_DT;
    return pitch_gyro;
}

static float Alpha = ARLFA;

uint8_t ComplementaryFilter_SetAlpha(float alpha)
{
    if(alpha < 0.9f || alpha > 0.999f) return 0;
    Alpha = alpha;
    return 1;
}

static float Filter_Update(void)
{
    return Alpha * Filter_Gyro() + (1 - Alpha) * Filter_ACCL();
}

void ComplementaryFilter_Init(void)
{
    Output.Pitch = 0;
    Output.PitchDot = 0;
    Output.YawDot = 0;
}


/* Control层每周期调用：电机关闭时允许后台刷新零偏，平衡中禁止 */
void ComplementaryFilter_SetRecalibAllowed(uint8_t allowed)
{
    Recalib_Allowed = allowed;
}

static void Win_Reset(void)
{
    Win_Count = 0;
    Win_SumX  = 0;
    Win_SumZ  = 0;
}

/* 一个原始样本，窗口满且静止时返回1（零偏已更新） */
static uint8_t Win_Feed(int16_t gx, int16_t gz)
{
    if(Win_Count == 0) { Win_MinX = gx; Win_MaxX = gx; Win_MinZ = gz; Win_MaxZ = gz; Win_StartAcc = Filter_ACCL(); }
    if(gx < Win_MinX) Win_MinX = gx;
    if(gx > Win_MaxX) Win_MaxX = gx;
    if(gz < Win_MinZ) Win_MinZ = gz;
    if(gz > Win_MaxZ) Win_MaxZ = gz;
    // 【曾犯的错误】最初只检查X（俯仰）是否静止，没检查Z（偏航）：
    //   待命或关电机时手拿着车水平转个方向，X不动，Z的转动速度被当成零偏记下，
    //   转向环随后一直"纠正"这个假的偏航角速度 → 车一边平衡一边自转
    if(Win_MaxX - Win_MinX > STILL_BAND_LSB || Win_MaxZ - Win_MinZ > STILL_BAND_LSB)
    {
        Win_Reset();            // 在动，重新开始
        return 0;
    }
    Win_SumX += gx;
    Win_SumZ += gz;
    if(++Win_Count < CALIB_SAMPLES) return 0;

    // 峰峰值只能排除抖动，排除不了"匀速慢慢扶正"（例如1°/s持续1秒）：
    // 再用加速度计确认整个窗口内倾角基本没变，否则这个匀速会被当成零偏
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

    Raw_Data.GyroX -= Gyro_OffsetX;     // 后面的Filter_Gyro()直接用去零偏后的值
    Raw_Data.GyroZ -= Gyro_OffsetZ;
    Output.Pitch    = Filter_Update();
    Output.PitchDot = Raw_Data.GyroX * GYRO_SENSITIVITY * (3.1415926f / 180.0f);
    Output.YawDot   = Raw_Data.GyroZ * GYRO_SENSITIVITY * (3.1415926f / 180.0f);
}

/**
 * ================================================================
 * [反馈层] 获取当前俯仰角（对外Get接口）
 * ================================================================
 */
void ComplementaryFilter_GetFeedBack(IMU_Feedback_t* output)
{
    *output = Output;
}

