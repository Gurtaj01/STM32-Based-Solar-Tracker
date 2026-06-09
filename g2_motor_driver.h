/* USER CODE BEGIN Header */
/*************************************************************************
 * @file    : g2_motor_driver.h
 * @brief   : Header for g2_motor_driver.c file.
 *************************************************************************/
/* USER CODE END Header */

#ifndef G2_MOTOR_DRIVER_H
#define G2_MOTOR_DRIVER_H

#include "stm32l4xx_hal.h"
#include <stdbool.h>

/* ── Pin definitions (adjust to match your wiring) ────────────── */
#define G2_PWM_PORT     GPIOA
#define G2_PWM_PIN      GPIO_PIN_0       /* PA0 -> TIM2_CH1 (AF1) */

#define G2_DIR_PORT     GPIOC
#define G2_DIR_PIN      GPIO_PIN_0

#define G2_SLP_PORT     GPIOC
#define G2_SLP_PIN      GPIO_PIN_1

#define G2_FLT_PORT     GPIOC
#define G2_FLT_PIN      GPIO_PIN_2

/* ── Public API ───────────────────────────────────────────────── */

/**
 * @brief  Initialise the G2 motor driver.
 *         Configures all GPIO pins, sets up TIM2 CH1 for ~20 kHz PWM,
 *         starts PWM at 0% duty, sets DIR low, SLP high.
 *         No .ioc or external init required.
 */
void G2_Init(void);

/**
 * @brief  Set motor output.
 * @param  output Signed value: -100 (full reverse) to +100 (full forward).
 *                0 = brake (PWM low, both outputs low).
 *                Clamped internally to [-100, +100].
 */
void G2_SetOutput(float output);

/**
 * @brief  Stop the motor (brake). Sets PWM to 0%, DIR low.
 */
void G2_Stop(void);

/**
 * @brief  Enter low-power sleep mode. Stops motor, drives SLP pin LOW.
 */
void G2_Sleep(void);

/**
 * @brief  Wake from sleep mode. Drives SLP pin HIGH, waits 1 ms to settle.
 */
void G2_Wake(void);

/**
 * @brief  Check the fault pin.
 * @retval true if a fault is active (FLT pin LOW), false otherwise
 */
bool G2_IsFault(void);

#endif /* G2_MOTOR_DRIVER_H */
