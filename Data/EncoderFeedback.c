#include "EncoderFeedback.h"

/* ============================================================
 * VAR_INPUT（通过Encoder_Get_L/R_Speed()内部读取）：
 *   脉冲增量（int32_t）→ 每5ms内编码器计数变化量
 *
 * VAR_OUTPUT（通过GetSpeed()对外暴露）：
 *   Speed_Output.Left_Speed  → 左轮轮速，单位rad/s
 *   Speed_Output.Right_Speed → 右轮轮速，单位rad/s
 *
 * VAR（内部状态）：
 *   Speed_Output → 最新换算结果缓存
 * ============================================================ 
 * */

static SpeedFeedback Speed_Output;

void EncoderFeedback_Update(void)
{
    Speed_Output.Left_Speed  = (float)Encoder_Get_L_Speed();
    Speed_Output.Right_Speed = (float)Encoder_Get_R_Speed();
}

void EncoderFeedback_GetSpeed(SpeedFeedback* Outputs)
{
    *Outputs = Speed_Output;
}
