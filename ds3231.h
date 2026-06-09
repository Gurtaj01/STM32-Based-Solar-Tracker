/* USER CODE BEGIN Header */
/*************************************************************************
 * @file    : ds3231.h
 * @brief   : Header for ds3231.c file.
 *************************************************************************/
/* USER CODE END Header */

#ifndef DS3231_H
#define DS3231_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32l4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* GPIO pin init for I2C1 (PB8/PB9) — call before DS3231_Begin() */
void DS3231_HW_Init(void);


/** Simple date time structure used by the DS3231 driver */
typedef struct {
    uint8_t sec;    // 0-59
    uint8_t min;    // 0-59
    uint8_t hour;   // 0-23
    uint8_t wday;   // 1-7 (DS3231 convention)
    uint8_t mday;   // 1-31
    uint8_t month;  // 1-12
    uint16_t year;  // full year, e.g. 2026
}
ds3231_datetime_t;

/* Initialization */
HAL_StatusTypeDef DS3231_Begin(I2C_HandleTypeDef *hi2c);

/* Read / write time */
HAL_StatusTypeDef DS3231_GetDateTime(ds3231_datetime_t *dt);
HAL_StatusTypeDef DS3231_SetDateTime(const ds3231_datetime_t *dt);

/* Validity helpers (OSF flag) */
HAL_StatusTypeDef DS3231_IsTimeValid(bool *valid);
HAL_StatusTypeDef DS3231_ClearOSF(void);

/* Optional: temperature readout (returns temperature * 100, e.g. 2512 -> 25.12°C) */
HAL_StatusTypeDef DS3231_ReadTempC_x100(int16_t *temp_c_x100);

/* Utility: set time from compile date/time (__DATE__ / __TIME__) */
HAL_StatusTypeDef DS3231_SetFromCompileTime(void);

#ifdef __cplusplus
}
#endif

#endif /* DS3231_H */
