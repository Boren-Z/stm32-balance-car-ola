#include "EncoderFeedback.h"

/* ============================================================
 * VAR_INPUT:
 *   Encoder_Get_L/R_Speed()   rad/s
 *
 * VAR_OUTPUT:
 *   Speed_Output.Left_Speed / Right_Speed   rad/s
 * ============================================================ */

static SpeedFeedback Speed_Output;

/**
  * @brief  [Feedback] Sample both wheel speeds, every 5 ms.
  * @param  None
  * @retval None
  */
void EncoderFeedback_Update(void)
{
    Speed_Output.Left_Speed  = (float)Encoder_Get_L_Speed();
    Speed_Output.Right_Speed = (float)Encoder_Get_R_Speed();
}

/**
  * @brief  [Feedback] Latest wheel speeds.
  * @param  Outputs: output
  * @retval None
  */
void EncoderFeedback_GetSpeed(SpeedFeedback* Outputs)
{
    *Outputs = Speed_Output;
}
