/* USER CODE BEGIN Header */
/*************************************************************************
 * Single-Axis Solar Tracker — Final Implementation
 *************************************************************************
 * @file    : main.c
 * @brief   : Top-level solar tracker control. Reads the DS3231 RTC,
 *            computes sun position with the NREL SPA algorithm, derives
 *            a target panel angle, converts it to a feedback voltage,
 *            and closes a PID loop on the AD7091R pot reading driving the
 *            Pololu G2 actuator. Includes sunrise/sunset stow logic.
 * authors  : Gurtaj Pannu (GP)
 *            Santiago Zaragoza (SZ)
 * date     : 6/7/2026
 * target   : NUCLEO-L4A6ZG
 *************************************************************************/
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "g2_motor_driver.h"
#include "pid_controller.h"
#include "ad7091r.h"
#include "ds3231.h"
#include "spa.h"
#include "SolarTrackerAlgorithm.h"
#include "angle_to_voltage.h"
#include <math.h>

/* Peripheral handles --------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
SPI_HandleTypeDef hspi1;

/* Function prototypes -------------------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);

/* ── Configuration ─────────────────────────────────────────────── */

/* SPA location: San Luis Obispo, CA */
#define SPA_LATITUDE      35.2828
#define SPA_LONGITUDE    -120.6596
#define SPA_ELEVATION     96.0       /* meters above sea level */
#define SPA_TIMEZONE_PST  -8.0
#define SPA_TIMEZONE_PDT  -7.0
#define SPA_PRESSURE      1013.0     /* millibars, standard */
#define SPA_TEMPERATURE   15.0       /* degrees C, average */
#define SPA_DELTA_UT1     0.0
#define SPA_DELTA_T       69.36      /* approximate for 2026 */
#define SPA_ATMOS_REFRACT 0.5667

/* Timing */
#define SPA_INTERVAL_MS   300000U    /* 5 minutes between SPA recalcs */
#define PID_PERIOD_MS     100U       /* 100 ms = 10 Hz PID loop */
#define SETTLE_COUNT_REQ  5          /* consecutive in-deadband reads to stop */
#define PID_TIMEOUT_MS    30000U     /* 30 second convergence timeout */

/* PID tuning */
#define PID_KP            10.0f
#define PID_KI            0.0f
#define PID_KD            0.5f
#define PID_DT            0.1f       /* matches PID_PERIOD_MS */
#define PID_IMAX          30.0f
#define PID_DEADBAND      0.02f      /* volts */

/* ADC averaging */
#define ADC_AVG_SAMPLES   8

/* Eastward (reset) position voltage */
#define EAST_VOLTAGE      0.48f      /* voltage at -20.6 degrees (safe limit) */

/* Actuator angle limits (from calibration table) */
#define OMEGA_MIN_DEG    -20.0f
#define OMEGA_MAX_DEG     21.0f

/* ── Debug variables (visible in debugger) ─────────────────────── */
volatile float dbg_voltage     = 0.0f;
volatile float dbg_target_volt = 0.0f;
volatile float dbg_omega       = 0.0f;
volatile float dbg_output      = 0.0f;
volatile float dbg_zenith      = 0.0f;
volatile float dbg_azimuth     = 0.0f;
volatile float dbg_sunset      = 0.0f;  /* sunset time in fractional hours */
volatile float dbg_sunrise     = 0.0f;  /* sunrise time in fractional hours */
volatile uint8_t dbg_hour      = 0;
volatile uint8_t dbg_min       = 0;
volatile uint8_t dbg_sec       = 0;
volatile uint32_t dbg_sec_until_next = 0;  /* seconds until next SPA recalc */

/* ── Helper: averaged ADC read ─────────────────────────────────── */
/*-------------------------------------------------------------------------
 * function : read_voltage_avg( )
 * INs      : hspi    - pointer to the SPI handle the AD7091R is on
 *            samples - number of conversions to average
 * OUTs     : float - mean of the sampled feedback voltages
 * action   : take 'samples' ADC voltage reads and return their average to
 *            smooth out noise on the pot wiper.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
static float read_voltage_avg(SPI_HandleTypeDef *hspi, uint8_t samples)
{
    float sum = 0.0f;
    for (uint8_t i = 0; i < samples; i++) {
        float v = 0.0f;
        AD7091R_ReadVoltage(hspi, &v);
        sum += v;
    }
    return sum / (float)samples;
}

/* ── Helper: determine if DST is active (US rules) ─────────────── */
/*-------------------------------------------------------------------------
 * function : get_timezone( )
 * INs      : dt - pointer to the current date-time from the RTC
 * OUTs     : double - UTC offset in hours (-7.0 for PDT, -8.0 for PST)
 * action   : apply US daylight-saving rules (DST starts second Sunday of
 *            March at 2:00 AM, ends first Sunday of November at 2:00 AM)
 *            to pick the correct timezone offset for the given date/time.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
static double get_timezone(const ds3231_datetime_t *dt)
{
    int month = dt->month;
    int day   = dt->mday;
    int hour  = dt->hour;

    /* Easy months: Apr-Oct always PDT, Dec-Feb always PST */
    if (month >= 4 && month <= 10) return SPA_TIMEZONE_PDT;
    if (month < 3 || month > 11)   return SPA_TIMEZONE_PST;

    /*
     * Day-of-week from DS3231: 1-7, but we don't know which day is Sunday.
     * Use Zeller-like formula to find day of week (0=Sun, 1=Mon, ..., 6=Sat).
     */
    int y = dt->year;
    int m = month;
    if (m < 3) { m += 12; y--; }
    int dow = (day + (13*(m+1))/5 + y + y/4 - y/100 + y/400) % 7;
    /* Zeller gives: 0=Sat, 1=Sun, 2=Mon, ... 6=Fri */
    /* Convert to: 0=Sun, 1=Mon, ..., 6=Sat */
    dow = (dow + 6) % 7;

    if (month == 3) {
        /* Find second Sunday: first Sunday + 7 */
        /* Day of first Sunday in March */
        int first_sun = 1 + ((7 - ((dow - day % 7 + 7) % 7 + 1) % 7 + 7) % 7);
        /* Simpler: what day-of-week is March 1? */
        int dow_mar1 = ((dow - (day - 1)) % 7 + 7) % 7;
        first_sun = (dow_mar1 == 0) ? 1 : (8 - dow_mar1);
        int second_sun = first_sun + 7;

        if (day > second_sun) return SPA_TIMEZONE_PDT;
        if (day < second_sun) return SPA_TIMEZONE_PST;
        /* day == second_sun: depends on hour */
        return (hour >= 2) ? SPA_TIMEZONE_PDT : SPA_TIMEZONE_PST;
    }

    if (month == 11) {
        /* Find first Sunday in November */
        int dow_nov1 = ((dow - (day - 1)) % 7 + 7) % 7;
        int first_sun = (dow_nov1 == 0) ? 1 : (8 - dow_nov1);

        if (day > first_sun) return SPA_TIMEZONE_PST;
        if (day < first_sun) return SPA_TIMEZONE_PDT;
        /* day == first_sun: depends on hour */
        return (hour >= 2) ? SPA_TIMEZONE_PST : SPA_TIMEZONE_PDT;
    }

    return SPA_TIMEZONE_PST;  /* fallback */
}

/* ── Helper: populate SPA inputs from DS3231 ───────────────────── */
/*-------------------------------------------------------------------------
 * function : update_spa( )
 * INs      : spa - pointer to the SPA data struct to populate and solve
 * OUTs     : int - 0 on success, -1 if the RTC read fails, else the SPA
 *            error code from spa_calculate()
 * action   : read the current date-time from the DS3231, fill in the SPA
 *            input fields (location, timezone, pressure, etc.) and run the
 *            SPA calculation. On RTC failure returns -1 so the caller can
 *            preserve the last target.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
static int update_spa(spa_data *spa)
{
    ds3231_datetime_t dt;
    if (DS3231_GetDateTime(&dt) != HAL_OK) {
        return -1;  /* RTC read failed */
    }

    spa->year      = dt.year;
    spa->month     = dt.month;
    spa->day       = dt.mday;
    spa->hour      = dt.hour;
    spa->minute    = dt.min;
    spa->second    = (double)dt.sec;

    spa->delta_ut1    = SPA_DELTA_UT1;
    spa->delta_t      = SPA_DELTA_T;
    spa->timezone     = get_timezone(&dt);
    spa->longitude    = SPA_LONGITUDE;
    spa->latitude     = SPA_LATITUDE;
    spa->elevation    = SPA_ELEVATION;
    spa->pressure     = SPA_PRESSURE;
    spa->temperature  = SPA_TEMPERATURE;
    spa->slope        = 0.0;
    spa->azm_rotation = 0.0;
    spa->atmos_refract = SPA_ATMOS_REFRACT;
    spa->function     = SPA_ZA_RTS;

    return spa_calculate(spa);
}

/* ══════════════════════════════════════════════════════════════════
 *  MAIN
 * ══════════════════════════════════════════════════════════════════ */
/*-------------------------------------------------------------------------
 * function : main( )
 * INs      : none
 * OUTs     : int - never returns (infinite control loop)
 * action   : init clocks, peripherals and all modules, then run the two-
 *            tier control loop: recalculate sun position on the SPA
 *            interval, apply sunrise/sunset stow logic, and close the PID
 *            loop at 10 Hz until the actuator settles within the deadband.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_SPI1_Init();

    /* ── Init all modules ─────────────────────────────────────── */
    AD7091R_HW_Init();
    AD7091R_Init(&hspi1);

    DS3231_HW_Init();
    if (DS3231_Begin(&hi2c1) != HAL_OK) Error_Handler();

    bool time_valid = false;
    if (DS3231_IsTimeValid(&time_valid) != HAL_OK) Error_Handler();
    if (!time_valid) {
        if (DS3231_SetFromCompileTime() != HAL_OK) Error_Handler();
    }

    G2_Init();

    SolarTracker_Init();

    PID_Init(PID_KP, PID_KI, PID_KD, PID_DT, PID_IMAX, PID_DEADBAND);

    /* ── State variables ──────────────────────────────────────── */
    spa_data spa;
    uint32_t last_spa_tick   = 0;
    uint8_t  settled_count   = 0;
    volatile uint8_t  loop_active     = 0;
    uint32_t loop_start_tick = 0;
    double   sunset_hour     = 24.0;  /* fractional hour, updated by SPA */
    double   sunrise_hour    = 0.0;   /* fractional hour, updated by SPA */
    uint8_t  stowed_tonight  = 0;     /* flag: already reset to east tonight */

    /* Force first SPA calculation immediately */
    last_spa_tick = HAL_GetTick() - SPA_INTERVAL_MS;

    /* ── Main loop ────────────────────────────────────────────── */
    while (1)
    {
        uint32_t now = HAL_GetTick();

        /* ── Tier 1: SPA recalculation every 5 minutes ────────── */
        if ((now - last_spa_tick) >= SPA_INTERVAL_MS)
        {
            last_spa_tick = now;

            int spa_err = update_spa(&spa);

            if (spa_err == 0)
            {
                /* Store sunrise/sunset times */
                sunrise_hour = spa.sunrise;
                sunset_hour  = spa.sunset;
                dbg_sunrise  = (float)sunrise_hour;
                dbg_sunset   = (float)sunset_hour;

                /* Check current time */
                ds3231_datetime_t dt_now;
                DS3231_GetDateTime(&dt_now);
                dbg_hour = dt_now.hour;
                dbg_min  = dt_now.min;
                dbg_sec  = dt_now.sec;
                double current_hour = (double)dt_now.hour
                                    + (double)dt_now.min / 60.0
                                    + (double)dt_now.sec / 3600.0;

                if (current_hour >= sunset_hour)
                {
                    /* Past sunset — reset to eastward position */
                    if (!stowed_tonight)
                    {
                        dbg_target_volt = EAST_VOLTAGE;
                        dbg_omega       = -22.4f;

                        PID_Reset();
                        settled_count   = 0;
                        loop_active     = 1;
                        loop_start_tick = now;
                        stowed_tonight  = 1;
                    }
                }
                else if (current_hour >= sunrise_hour)
                {
                    /* Between sunrise and sunset — track normally */
                    stowed_tonight = 0;

                    dbg_zenith  = (float)spa.zenith;
                    dbg_azimuth = (float)spa.azimuth_astro;

                    float omega = SolarTracker_ComputeOmega(
                        (float)spa.zenith,
                        (float)spa.azimuth_astro
                    );

                    if (!isnan(omega))
                    {
                        /* Skip if omega is outside actuator range */
                        if (omega >= OMEGA_MIN_DEG && omega <= OMEGA_MAX_DEG)
                        {
                            dbg_omega       = omega;
                            dbg_target_volt = angle_to_voltage(omega);

                            PID_Reset();
                            settled_count   = 0;
                            loop_active     = 1;
                            loop_start_tick = now;
                        }
                        /* else: omega out of range, don't move */
                    }
                }
                else
                {
                    /* Before sunrise — stay stowed east */
                    if (!stowed_tonight)
                    {
                        dbg_target_volt = EAST_VOLTAGE;
                        dbg_omega       = -22.4f;

                        PID_Reset();
                        settled_count   = 0;
                        loop_active     = 1;
                        loop_start_tick = now;
                        stowed_tonight  = 1;
                    }
                }
            }
        }

        /* ── Tier 2: PID control loop at 10 Hz ────────────────── */
        if (loop_active)
        {
            /* Read averaged ADC voltage */
            dbg_voltage = read_voltage_avg(&hspi1, ADC_AVG_SAMPLES);

            /* PID compute */
            float raw_output = PID_Compute(dbg_target_volt, dbg_voltage);

            dbg_output = raw_output;

            /* Stop motor when inside deadband, drive when outside */
            float error = dbg_target_volt - dbg_voltage;
            if (error > -PID_DEADBAND && error < PID_DEADBAND)
            {
                G2_Stop();
                settled_count++;
                if (settled_count >= SETTLE_COUNT_REQ)
                {
                    loop_active = 0;
                }
            }
            else
            {
                settled_count = 0;
                G2_SetOutput(raw_output);
            }

            HAL_Delay(PID_PERIOD_MS);
        }
        else
        {
            /* Loop inactive — sleep until next SPA tick */
            uint32_t elapsed = HAL_GetTick() - last_spa_tick;
            if (elapsed < SPA_INTERVAL_MS)
                dbg_sec_until_next = (SPA_INTERVAL_MS - elapsed) / 1000U;
            else
                dbg_sec_until_next = 0;
            HAL_Delay(1000);
        }
    }
}


/* ══════════════════════════════════════════════════════════════════
 *  CubeMX-generated peripheral init functions
 * ══════════════════════════════════════════════════════════════════ */

/*-------------------------------------------------------------------------
 * function : SystemClock_Config( )
 * INs      : none
 * OUTs     : none
 * action   : configure the MSI oscillator at 4 MHz as SYSCLK with no PLL,
 *            set AHB/APB prescalers, and apply flash latency. Calls
 *            Error_Handler() on any failure.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
    RCC_OscInitStruct.MSIState = RCC_MSI_ON;
    RCC_OscInitStruct.MSICalibrationValue = 0;
    RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                                |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
    {
        Error_Handler();
    }
}

/*-------------------------------------------------------------------------
 * function : MX_I2C1_Init( )
 * INs      : none
 * OUTs     : none
 * action   : initialize the I2C1 peripheral (7-bit addressing, analog and
 *            digital filters) for the DS3231 RTC. Calls Error_Handler() on
 *            any failure.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;
    hi2c1.Init.Timing = 0x00000508;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
    {
        Error_Handler();
    }
}

/*-------------------------------------------------------------------------
 * function : MX_SPI1_Init( )
 * INs      : none
 * OUTs     : none
 * action   : initialize the SPI1 peripheral in master mode, 12-bit data,
 *            for the AD7091R ADC. Calls Error_Handler() on any failure.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
static void MX_SPI1_Init(void)
{
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_12BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 7;
    hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
}

/*-------------------------------------------------------------------------
 * function : MX_GPIO_Init( )
 * INs      : none
 * OUTs     : none
 * action   : enable the GPIO port clocks and configure the board's
 *            on-board pins (user button, LEDs, USB, ST-Link UART). Module
 *            pins are configured by their own driver HW_Init functions.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    HAL_PWREx_EnableVddIO2();

    HAL_GPIO_WritePin(GPIOB, LD3_Pin|LD2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = B1_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = LD3_Pin|LD2_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = STLK_RX_Pin|STLK_TX_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_LPUART1;
    HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = USB_SOF_Pin|USB_ID_Pin|USB_DM_Pin|USB_DP_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/*-------------------------------------------------------------------------
 * function : Error_Handler( )
 * INs      : none
 * OUTs     : none
 * action   : disable interrupts and spin forever — entered on any fatal
 *            init failure.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
/*-------------------------------------------------------------------------
 * function : assert_failed( )
 * INs      : file - source file name where the assert failed
 *            line - line number where the assert failed
 * OUTs     : none
 * action   : reported when a HAL assert_param() check fails; currently a
 *            no-op stub (parameters unused).
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
