/* USER CODE BEGIN Header */
/*************************************************************************
 * @file    : angle_to_voltage.h
 * @brief   : Header for angle_to_voltage.c file.
 *************************************************************************/
/* USER CODE END Header */

#ifndef ANGLE_TO_VOLTAGE_H
#define ANGLE_TO_VOLTAGE_H

/**
 * @brief  Convert a target angle (degrees) to potentiometer voltage (V).
 *         Uses piecewise linear interpolation between calibration points.
 * @param  angle_deg  Target angle in degrees (range: -22.4 to 21.7)
 * @retval Corresponding voltage in volts (range: 0.35 to 3.0)
 */
float angle_to_voltage(float angle_deg);

#endif /* ANGLE_TO_VOLTAGE_H */
