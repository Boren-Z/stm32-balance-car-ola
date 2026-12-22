#include "stm32f10x.h"
#include "Online_Tuning.h"
#include "Control_Arrangement.h"
#include "ComplementaryFilter.h"
#include "EncoderFeedback.h"
#include "ADC_Battery.h"
#include "debugging_USART.h"
#include <string.h>
#include <stdlib.h>

/**
 * ================================================================
 * 【定位】调试基础设施 - 在线调参 + 遥测
 * ================================================================
 *
 * 和debugging_USART一样是"脚手架"，不属于五层塔的业务逻辑
 * 通过Control层的Set/Get接口改参数、读中间量，不直接碰PID实例
 *
 * 数据流：
 *   上位机 --文本命令--> USART2中断 → 环形缓冲 → Online_Tuning_Poll()解析
 *                                                   → Control_SetPara()
 *   上位机 <--JustFloat-- DMA ← Online_Tuning_SendTelemetry()
 *
 * 【命令格式】（ASCII，一行一条，'\n'或'\r'结尾，大写）
 *   SET <环> <字段> <数值>
 *       环：  VEL  THETA  THETADOT  MOTOR  TURN
 *       字段：KP   KI     KD        ILIM（积分限幅±值）
 *       例：  SET THETA KP 8.5
 *   EN 1 / EN 0      上位机使能 / 急停电机
 *   SPD 0.2          目标线速度（m/s）
 *   WLIM 15          目标轮速限幅（rad/s，1~40）
 *   ALPHA 0.99       互补滤波系数（0.9~0.999）
 *   ZERO 3.5         机械零点（°，-15~15）：车平衡时的倾角读数
 *   MODE 0 / MODE 1  控制律：0串级PID 1LQR（只能在关闭/待命时切换）
 *
 *   固件不回文本（会打乱JustFloat二进制流），
 *   成功执行的命令数放在遥测最后一个通道里，上位机据此确认
 *
 * 【遥测格式：VOFA+ JustFloat】
 *   N个小端float + 帧尾 00 00 80 7F
 *   Cortex-M3本身是小端，float直接memcpy即可
 * ================================================================
 */

#define LINE_MAX   48

static char     Line_Buf[LINE_MAX];
static uint8_t  Line_Len      = 0;
static uint8_t  Line_Overflow = 0;
static uint32_t Cmd_OK_Count  = 0;   // 成功执行的命令数，通过遥测回传

static const char* const Loop_Names[]  = {"VEL", "THETA", "THETADOT", "MOTOR", "TURN"};
static const char* const Field_Names[] = {"KP", "KI", "KD", "ILIM"};

/* 在名字表里查找token，找到返回下标，找不到返回-1 */
static int Find_Name(const char* const* table, int count, const char* token)
{
    for(int i = 0; i < count; i++)
    {
        if(strcmp(table[i], token) == 0) return i;
    }
    return -1;
}

/* 解析并执行一行命令，成功返回1 */
static uint8_t Execute_Line(char* line)
{
    char* cmd = strtok(line, " ");
    if(cmd == NULL) return 0;

    if(strcmp(cmd, "SET") == 0)
    {
        char* loop_s  = strtok(NULL, " ");
        char* field_s = strtok(NULL, " ");
        char* value_s = strtok(NULL, " ");
        if(loop_s == NULL || field_s == NULL || value_s == NULL) return 0;

        int loop  = Find_Name(Loop_Names,  sizeof(Loop_Names)  / sizeof(Loop_Names[0]),  loop_s);
        int field = Find_Name(Field_Names, sizeof(Field_Names) / sizeof(Field_Names[0]), field_s);
        if(loop < 0 || field < 0) return 0;

        return Control_SetPara((Control_Loop_t)loop, (Control_Field_t)field, (float)atof(value_s));
    }
    if(strcmp(cmd, "EN") == 0)
    {
        char* value_s = strtok(NULL, " ");
        if(value_s == NULL) return 0;
        Control_SetEnable(atoi(value_s) != 0);
        return 1;
    }
    if(strcmp(cmd, "WLIM") == 0)
    {
        char* value_s = strtok(NULL, " ");
        if(value_s == NULL) return 0;
        return Control_SetOmegaLimit((float)atof(value_s));
    }
    if(strcmp(cmd, "ZERO") == 0)
    {
        char* value_s = strtok(NULL, " ");
        if(value_s == NULL) return 0;
        return Control_SetPitchZero((float)atof(value_s));
    }
    if(strcmp(cmd, "ALPHA") == 0)
    {
        char* value_s = strtok(NULL, " ");
        if(value_s == NULL) return 0;
        return ComplementaryFilter_SetAlpha((float)atof(value_s));
    }
    if(strcmp(cmd, "SPD") == 0)
    {
        char* value_s = strtok(NULL, " ");
        if(value_s == NULL) return 0;
        Control_SetMoveSpeed((float)atof(value_s));
        return 1;
    }
    if(strcmp(cmd, "MODE") == 0)
    {
        char* value_s = strtok(NULL, " ");
        if(value_s == NULL) return 0;
        return Control_SetMode((uint8_t)atoi(value_s));
    }
    return 0;
}

/**
 * ================================================================
 * 从环形缓冲取字节，拼成一行后执行
 * 超长行整行丢弃（Line_Overflow），直到遇到下一个行尾再恢复
 * ================================================================
 */
void Online_Tuning_Poll(void)
{
    uint8_t ch;
    while(Debugging_USART_ReadByte(&ch))
    {
        if(ch == '\n' || ch == '\r')
        {
            if(Line_Len > 0 && !Line_Overflow)
            {
                Line_Buf[Line_Len] = '\0';
                if(Execute_Line(Line_Buf)) Cmd_OK_Count++;
            }
            Line_Len      = 0;
            Line_Overflow = 0;
        }
        else if(Line_Len < LINE_MAX - 1)
        {
            Line_Buf[Line_Len++] = (char)ch;
        }
        else
        {
            Line_Overflow = 1;
        }
    }
}

/**
 * ================================================================
 * 发送一帧遥测，通道顺序必须与上位机tuner.py的CHANNELS一致：
 *   0 pitch       实际倾角(°)       1 pitch_ref     目标倾角(°)
 *   2 pitch_dot   实际角速度(rad/s) 3 pitch_dot_ref 目标角速度(rad/s)
 *   4 x_dot       线速度(m/s)       5 x_dot_ref     目标线速度(m/s)
 *   6 omega_ref   目标轮速(rad/s)   7 wheel_L       左轮速
 *   8 wheel_R     右轮速            9 vbat          电池电压(V)
 *  10 cmd_ok      已执行命令数     11 enabled       电机使能（0关 1运行 2待命）
 *  12 yaw_dot     偏航角速度(rad/s)，诊断转向环/自转用
 *  13 x           LQR位置(m)        14 v             轮轴速度(m/s)
 *  15 acc_ref     目标线加速度(m/s²)，两种控制律的输出
 *  16 mode        控制律（0串级PID 1LQR）
 *  17 yaw         航向角(rad)，陀螺积分，启动时清零
 *  18 omega_diff  左右轮差速(rad/s)，转向控制的输出
 * ================================================================
 */
void Online_Tuning_SendTelemetry(void)
{
    IMU_Feedback_t  imu;
    SpeedFeedback   speed;
    Control_Debug_t dbg;
    ComplementaryFilter_GetFeedBack(&imu);
    EncoderFeedback_GetSpeed(&speed);
    Control_GetDebug(&dbg);

    const float RAD2DEG = 180.0f / 3.1415926f;
    float ch[TUNING_CHANNEL_NUM] =
    {
        imu.Pitch,
        dbg.theta_ref * RAD2DEG,
        imu.PitchDot,
        dbg.theta_dot_ref,
        dbg.x_dot,
        dbg.x_dot_ref,
        dbg.omega_ref,
        speed.Left_Speed,
        speed.Right_Speed,
        Battery_GetVoltage(),
        (float)Cmd_OK_Count,
        (float)dbg.enabled,
        imu.YawDot,
        dbg.x,
        dbg.v,
        dbg.acc_ref,
        (float)dbg.mode,
        dbg.yaw,
        dbg.omega_diff,
    };

    uint8_t frame[TUNING_CHANNEL_NUM * 4 + 4];
    memcpy(frame, ch, TUNING_CHANNEL_NUM * 4);
    frame[TUNING_CHANNEL_NUM * 4 + 0] = 0x00;     // JustFloat帧尾
    frame[TUNING_CHANNEL_NUM * 4 + 1] = 0x00;
    frame[TUNING_CHANNEL_NUM * 4 + 2] = 0x80;
    frame[TUNING_CHANNEL_NUM * 4 + 3] = 0x7F;

    Debugging_USART_SendBytes_DMA(frame, sizeof(frame));
}
