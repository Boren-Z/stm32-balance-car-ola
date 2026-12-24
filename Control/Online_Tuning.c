#include "stm32f10x.h"
#include "Online_Tuning.h"
#include "Control_Arrangement.h"
#include "ComplementaryFilter.h"
#include "EncoderFeedback.h"
#include "ADC_Battery.h"
#include "debugging_USART.h"
#include <string.h>
#include <stdlib.h>

/* Online tuning and telemetry, through the Control layer's Set/Get interfaces only.
 *
 * Commands (ASCII, one per line, upper case):
 *   SET <VEL|THETA|THETADOT|MOTOR|TURN> <KP|KI|KD|ILIM> <value>
 *   EN 1 / EN 0      enable / E-stop
 *   SPD 0.2          target speed (m/s)
 *   WLIM 15          wheel speed limit (rad/s)
 *   ALPHA 0.99       complementary filter coefficient
 *   ZERO 3.5         mechanical zero (deg)
 *   MODE 0 / MODE 1  cascade PID / LQR
 * No text replies (would break JustFloat); cmd_ok in telemetry is the ack.
 *
 * Telemetry: VOFA+ JustFloat, little-endian floats + tail 00 00 80 7F.
 */

#define LINE_MAX   48

static char     Line_Buf[LINE_MAX];
static uint8_t  Line_Len      = 0;
static uint8_t  Line_Overflow = 0;
static uint32_t Cmd_OK_Count  = 0;

static const char* const Loop_Names[]  = {"VEL", "THETA", "THETADOT", "MOTOR", "TURN"};
static const char* const Field_Names[] = {"KP", "KI", "KD", "ILIM"};

/**
  * @brief  [Debug] Look up a token in a name table.
  * @param  table: names
  * @param  count: table size
  * @param  token: string to find
  * @retval Index, or -1 if not found
  */
static int Find_Name(const char* const* table, int count, const char* token)
{
    for(int i = 0; i < count; i++)
    {
        if(strcmp(table[i], token) == 0) return i;
    }
    return -1;
}

/**
  * @brief  [Debug] Parse and execute one command line.
  * @param  line: command line
  * @retval 1 = success, 0 = invalid
  */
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
  * @brief  [Debug] Assemble lines from the RX buffer and execute them. Over-long lines are dropped.
  * @param  None
  * @retval None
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
  * @brief  [Debug] Send one telemetry frame. Channel order:
  *          0 pitch      1 pitch_ref      2 pitch_dot  3 pitch_dot_ref
  *          4 x_dot      5 x_dot_ref      6 omega_ref  7 wheel_L
  *          8 wheel_R    9 vbat          10 cmd_ok    11 enabled
  *         12 yaw_dot   13 x             14 v         15 acc_ref
  *         16 mode      17 yaw           18 omega_diff
  * @param  None
  * @retval None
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
    frame[TUNING_CHANNEL_NUM * 4 + 0] = 0x00;
    frame[TUNING_CHANNEL_NUM * 4 + 1] = 0x00;
    frame[TUNING_CHANNEL_NUM * 4 + 2] = 0x80;
    frame[TUNING_CHANNEL_NUM * 4 + 3] = 0x7F;

    Debugging_USART_SendBytes_DMA(frame, sizeof(frame));
}
