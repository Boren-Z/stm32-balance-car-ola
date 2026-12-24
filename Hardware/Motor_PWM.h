#ifndef	__MOTOR_PWM_H
#define	__MOTOR_PWM_H
#include "stm32f10x.h"

void Double_Motors_Init(void);

void Motor_Speed_Set(int16_t Left_Speed, int16_t Right_Speed);
/*
 * TB6612FNG H-bridge truth table
 * ================================================================
 * IN1   IN2   PWM   STBY  OUT1  OUT2  Mode
 * ----------------------------------------------------------------
 * H     H     H/L   H     L     L     Short brake
 * L     H     H     H     L     H     CCW
 * L     H     L     H     L     L     Short brake
 * H     L     H     H     H     L     CW
 * H     L     L     H     L     L     Short brake
 * L     L     H     H     OFF   OFF   Stop (coast, high impedance)
 * H/L   H/L   H/L   L     OFF   OFF   Standby
 * ================================================================
 *
 * Motor_Speed_Set():
 *   speed > 0  right IN1=H IN2=L (CW), left IN1=L IN2=H (CCW, mirrored)
 *   speed = 0  short brake (coast is too slow for balancing)
 *   STBY stays high
 * ================================================================
 */





#endif	//!__MOTOR_PWM_H
