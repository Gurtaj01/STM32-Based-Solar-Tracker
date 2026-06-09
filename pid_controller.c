/**
 * @file    pid_controller.c
 * @brief   Discrete PID controller with anti-windup and deadband
 *
 * All state is internal — no structs or handles needed by the caller.
 */

#include "pid_controller.h"

/* ── Gains and parameters (set once in PID_Init) ─────────────── */
static float s_kp;
static float s_ki;
static float s_kd;
static float s_dt;
static float s_integral_max;
static float s_deadband;

/* ── Internal state ───────────────────────────────────────────── */
static float s_integral;
static float s_prev_error;

/* ── Last computed terms (for telemetry) ──────────────────────── */
static float s_last_p;
static float s_last_i;
static float s_last_d;

/* ── Public API ───────────────────────────────────────────────── */

void PID_Init(float kp, float ki, float kd,
              float dt, float integral_max, float deadband)
{
    s_kp           = kp;
    s_ki           = ki;
    s_kd           = kd;
    s_dt           = dt;
    s_integral_max = integral_max;
    s_deadband     = deadband;

    s_integral   = 0.0f;
    s_prev_error = 0.0f;
    s_last_p     = 0.0f;
    s_last_i     = 0.0f;
    s_last_d     = 0.0f;
}

void PID_Reset(void)
{
    s_integral   = 0.0f;
    s_prev_error = 0.0f;
    s_last_p     = 0.0f;
    s_last_i     = 0.0f;
    s_last_d     = 0.0f;
}

float PID_Compute(float setpoint, float measured)
{
    float error = setpoint - measured;

    /* Deadband: small error → zero output, freeze integral */
    if (error > -s_deadband && error < s_deadband) {
        s_last_p = 0.0f;
        s_last_i = s_ki * s_integral;  /* report frozen value */
        s_last_d = 0.0f;
        s_prev_error = error;
        return 0.0f;
    }

    /* P term */
    float p = s_kp * error;

    /* I term with anti-windup clamp */
    s_integral += error * s_dt;
    if (s_integral >  s_integral_max) s_integral =  s_integral_max;
    if (s_integral < -s_integral_max) s_integral = -s_integral_max;
    float i = s_ki * s_integral;

    /* D term (backward difference) */
    float d = s_kd * (error - s_prev_error) / s_dt;
    s_prev_error = error;

    /* Sum and clamp to [-100, +100] */
    float output = p + i + d;
    if (output >  100.0f) output =  100.0f;
    if (output < -100.0f) output = -100.0f;

    /* Store for telemetry */
    s_last_p = p;
    s_last_i = i;
    s_last_d = d;

    return output;
}

void PID_GetTerms(float *p, float *i, float *d)
{
    if (p) *p = s_last_p;
    if (i) *i = s_last_i;
    if (d) *d = s_last_d;
}
