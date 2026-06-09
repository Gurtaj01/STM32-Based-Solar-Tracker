/* USER CODE BEGIN Header */
/*************************************************************************
 * @file    : ad7091r.h
 * @brief   : Header for ad7091r.c file.
 *************************************************************************/
/* USER CODE END Header */

#ifndef AD7091R_H
#define AD7091R_H

#include "stm32l4xx_hal.h"

/* ── Status codes ─────────────────────────────────────────────── */
typedef enum {
    AD7091R_OK       = 0,
    AD7091R_ERR_SPI  = 1,
    AD7091R_ERR_INIT = 2
} AD7091R_Status;

/* ── Public API ───────────────────────────────────────────────── */

/**
 * @brief  Configure all GPIO pins and SPI1 peripheral for the AD7091R.
 *         Call this before AD7091R_Init(). No .ioc configuration needed.
 *
 * Configures:
 *   PA1  -> SPI1_SCK   (AF5)
 *   PA6  -> SPI1_MISO  (AF5)
 *   PA7  -> SPI1_MOSI  (AF5)
 *   PA4  -> ADC_CS     (GPIO output, default HIGH)
 *   PB0  -> ADC_CONVST (GPIO output, default HIGH)
 *   SPI1 -> Full-duplex master, 12-bit, MSB first, CPOL=0, CPHA=1Edge
 *
 * @param  hspi  Pointer to SPI handle to be populated (e.g. &hspi1)
 */
void AD7091R_HW_Init(void);

/**
 * @brief  Initialise the AD7091R.
 *         Waits for internal 2.5 V reference to settle (50 ms),
 *         then performs the mandatory software reset.
 * @param  hspi  Pointer to the HAL SPI handle (e.g. &hspi1)
 * @retval AD7091R_OK on success
 */
AD7091R_Status AD7091R_Init(SPI_HandleTypeDef *hspi);

/**
 * @brief  Read the raw 12-bit conversion result (0 – 4095).
 * @param  hspi    Pointer to the HAL SPI handle
 * @param  raw_out Pointer to store the 12-bit result
 * @retval AD7091R_OK on success
 */
AD7091R_Status AD7091R_ReadRaw(SPI_HandleTypeDef *hspi, uint16_t *raw_out);

/**
 * @brief  Read and convert to voltage (0.0 – 2.5 V).
 * @param  hspi      Pointer to the HAL SPI handle
 * @param  volts_out Pointer to store the voltage
 * @retval AD7091R_OK on success
 */
AD7091R_Status AD7091R_ReadVoltage(SPI_HandleTypeDef *hspi, float *volts_out);

#endif /* AD7091R_H */
