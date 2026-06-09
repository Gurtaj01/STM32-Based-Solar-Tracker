/* USER CODE BEGIN Header */
/*************************************************************************
 * @file    : pid_controller.h
 * @brief   : Header for pid_controller.c file.
 *************************************************************************/
/* USER CODE END Header */

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

/* ── Public API ───────────────────────────────────────────────── */

/**
 * @brief  Initialise PID with given gains and parameters.
 * @param  kp           Proportional gain
 * @param  ki           Integral gain
 * @param  kd           Derivative gain
 * @param  dt           Time step in seconds (e.g. 0.1 for 10 Hz)
 * @param  integral_max Max absolute value of integral accumulator
 * @param  deadband     Error magnitude below which output is zero
 */
void PID_Init(float kp, float ki, float kd,
              float dt, float integral_max, float deadband);

/**
 * @brief  Reset internal state (integral, previous error).
 *         Gains and parameters are preserved.
 */
void PID_Reset(void);

/**
 * @brief  Compute one PID iteration.
 * @param  setpoint Target value (target angle)
 * @param  measured Current measured value (current angle)
 * @retval Control output clamped to [-100, +100]
 */
float PID_Compute(float setpoint, float measured);

/**
 * @brief  Get the last computed P, I, D terms for telemetry.
 * @param  p  Pointer to store P term (can be NULL)
 * @param  i  Pointer to store I term (can be NULL)
 * @param  d  Pointer to store D term (can be NULL)
 */
void PID_GetTerms(float *p, float *i, float *d);

#endif /* PID_CONTROLLER_H */
