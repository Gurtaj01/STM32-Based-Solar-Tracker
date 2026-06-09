/* USER CODE BEGIN Header */
/*************************************************************************
 * AD7091R-BRMZ 12-bit ADC Driver
 *************************************************************************
 * @file    : ad7091r.c
 * @brief   : Driver for the AD7091R-BRMZ 12-bit SPI ADC. Normal reads use
 *            HAL_SPI_TransmitReceive; the mandatory power-up software reset
 *            bit-bangs SCK (PA1) for precise CS timing, then restores AF5.
 * authors  : Gurtaj Pannu (GP)
 *            Santiago Zaragoza (SZ)
 * date     : 6/7/2026
 * target   : NUCLEO-L4A6ZG
 *************************************************************************
 * AD7091R read sequence (without BUSY indicator):
 *   1. CONVST falling edge samples input & starts conversion
 *   2. CONVST must return HIGH before conversion ends (prevents power-down)
 *   3. CS must be HIGH before end of conversion (prevents BUSY mode)
 *   4. After 650 ns conversion completes, pull CS LOW
 *   5. MSB (DB11) appears on SDO at CS falling edge
 *   6. DB10–DB0 shift out on subsequent SCLK falling edges
 *   7. 12th SCLK falling edge returns SDO to high-Z
 *   8. Pull CS HIGH, wait t_quiet (50 ns), ready for next conversion
 *
 * Software reset sequence:
 *   1. Pulse CONVST (start a conversion, wait for EOC)
 *   2. Pull CS LOW (begin reading)
 *   3. Between 2nd and 8th SCLK cycle, pull CS HIGH (short-cycle)
 *   4. Pulse CONVST again (reset executes at end of this conversion)
 *************************************************************************/
/* USER CODE END Header */

#include "ad7091r.h"

/* ── Pin definitions ──────────────────────────────────────────── */
/*  These must match your CubeMX labels / pin assignments.        */

/* CS = PA4 */
#define CS_PORT     GPIOA
#define CS_PIN      GPIO_PIN_4

/* CONVST = PB0 */
#define CONVST_PORT GPIOB
#define CONVST_PIN  GPIO_PIN_0

/* SCK = PA1 (used during bit-bang reset only) */
#define SCK_PORT    GPIOA
#define SCK_PIN_NUM 1U          /* pin number for register math   */

/* ── Internal reference ───────────────────────────────────────── */
#define AD7091R_VREF        5.0f
#define AD7091R_RESOLUTION  4096U   /* 2^12 */

/* ── Timing helpers ───────────────────────────────────────────── */
/*
 * At 4 MHz SYSCLK a single NOP is 250 ns.
 * delay_us(n) gives ~n microseconds — good enough for our needs.
 * For longer waits we use HAL_Delay (ms).
 */
static inline void delay_us(volatile uint32_t us)
{
    /* ~4 loop iterations ≈ 1 µs at 4 MHz (each iteration ~250 ns) */
    us *= 4;
    while (us--) {
        __NOP();
    }
}

/* ── Low-level pin helpers ────────────────────────────────────── */

static inline void cs_low(void)
{
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET);
}

static inline void cs_high(void)
{
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
}

static inline void convst_low(void)
{
    HAL_GPIO_WritePin(CONVST_PORT, CONVST_PIN, GPIO_PIN_RESET);
}

static inline void convst_high(void)
{
    HAL_GPIO_WritePin(CONVST_PORT, CONVST_PIN, GPIO_PIN_SET);
}

/* ── Conversion trigger ───────────────────────────────────────── */
/*
 * Pulse CONVST low -> high, then wait for conversion to finish.
 *
 * Timing:
 *   - CONVST low pulse:  t7  ≥ 10 ns  (we hold ~1 µs — plenty)
 *   - Conversion time:   t8  ≤ 650 ns  (we wait ~2 µs — safe margin)
 *   - CS must be HIGH during conversion to avoid BUSY mode:
 *     cs_high() is called before this function in normal flow.
 */
static void start_conversion(void)
{
    convst_low();               /* falling edge samples analog input */
    delay_us(1);                /* hold low ~1 µs  (t7 = 10 ns min) */
    convst_high();              /* must go high before EOC           */
    delay_us(2);                /* wait ~2 µs for 650 ns conversion  */
}

/* ── Bit-bang SCK helpers (used only during software reset) ──── */
/*
 * Temporarily switch PA1 from AF5 (SPI1_SCK) to GPIO output
 * so we can manually toggle the clock with precise CS control.
 *
 * MODER bits for PA1 are bits [3:2] of GPIOA->MODER:
 *   00 = input
 *   01 = general purpose output
 *   10 = alternate function
 *   11 = analog
 *
 * AFR[0] bits for PA1 are bits [7:4]:
 *   AF5 = 0101 = 5
 */
static void sck_to_gpio_output(void)
{
    /* Set PA1 MODER to output (01) — clear bit 3, set bit 2 */
    GPIOA->MODER &= ~GPIO_MODER_MODE1;      /* clear both bits    */
    GPIOA->MODER |=  GPIO_MODER_MODE1_0;     /* set 01 = output    */

    /* Drive SCK low (idle state, CPOL=0) */
    GPIOA->BSRR = (1U << (SCK_PIN_NUM + 16)); /* reset PA1 = low   */
}

static void sck_to_af5(void)
{
    /* Set PA1 MODER to alternate function (10) */
    GPIOA->MODER &= ~GPIO_MODER_MODE1;      /* clear both bits    */
    GPIOA->MODER |=  GPIO_MODER_MODE1_1;     /* set 10 = AF        */

    /* AFR[0] bits [7:4] for PA1 should already be AF5 from CubeMX.
     * Re-write it to be safe: */
    GPIOA->AFR[0] &= ~GPIO_AFRL_AFSEL1;                  /* clear  */
    GPIOA->AFR[0] |=  (5U << GPIO_AFRL_AFSEL1_Pos);      /* AF5    */
}

static inline void sck_high(void)
{
    GPIOA->BSRR = (1U << SCK_PIN_NUM);       /* set PA1 = high     */
}

static inline void sck_low(void)
{
    GPIOA->BSRR = (1U << (SCK_PIN_NUM + 16)); /* reset PA1 = low   */
}

/*
 * Bit-bang one SCK cycle.
 * At 4 MHz, each half-period is ~1 µs — way above the 80 ns minimum
 * pulse width required by the AD7091R at any SCLK frequency ≤ 50 MHz.
 */
static void sck_pulse(void)
{
    sck_high();
    delay_us(1);
    sck_low();
    delay_us(1);
}

/* ── Software reset ───────────────────────────────────────────── */
/*
 * Mandatory at power-up.  Failure to reset can cause device malfunction.
 *
 * Sequence (from datasheet):
 *   1. Start a conversion                        (CONVST pulse)
 *   2. Pull CS low after conversion completes     (begin read)
 *   3. Between 2nd and 8th SCLK, pull CS high     (short-cycle = reset cmd)
 *   4. Start another conversion                   (reset executes at EOC)
 *
 * We bit-bang SCK so we have exact control over CS vs SCLK timing.
 */
static void software_reset(void)
{
    /* Disable SPI peripheral so it doesn't fight over PA1 */
    SPI1->CR1 &= ~SPI_CR1_SPE;

    /* Switch PA1 from AF5 to GPIO output */
    sck_to_gpio_output();

    /* Ensure CS is high and SCK is low before we start */
    cs_high();
    sck_low();

    /* ── Step 1: Start a conversion ─────────────────────────── */
    start_conversion();

    /* ── Step 2: Pull CS low (begin the read) ────────────────── */
    cs_low();
    delay_us(1);        /* t12: ≥ 8 ns after EOC — 1 µs is fine  */

    /* ── Step 3: Bit-bang 4 SCLK cycles, then pull CS high ──── */
    /*   4 cycles puts us solidly between the 2nd and 8th edge.   */
    sck_pulse();        /* SCLK cycle 1 */
    sck_pulse();        /* SCLK cycle 2 */
    sck_pulse();        /* SCLK cycle 3 */
    sck_pulse();        /* SCLK cycle 4 */

    cs_high();          /* short-cycle: this IS the reset command  */
    delay_us(1);

    /* ── Step 4: Start another conversion (reset executes at EOC) */
    start_conversion();

    /* ── Restore PA1 to AF5 so SPI1 owns it again ───────────── */
    sck_to_af5();

    /* Re-enable SPI peripheral */
    SPI1->CR1 |= SPI_CR1_SPE;
}

/* ── Public API ───────────────────────────────────────────────── */

/*-------------------------------------------------------------------------
 * function : AD7091R_HW_Init( )
 * INs      : none
 * OUTs     : none
 * action   : enable GPIOA/GPIOB clocks and configure the ADC pins —
 *            PA1 (SCK), PA6 (MISO), PA7 (MOSI) as AF5; PA4 (CS) and
 *            PB0 (CONVST) as outputs idling HIGH. Call before AD7091R_Init().
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
void AD7091R_HW_Init(void)
{
    /* ── Enable GPIO clocks ───────────────────────────────────── */
    __HAL_RCC_GPIOA_CLK_ENABLE();   /* PA1, PA4, PA6, PA7 */
    __HAL_RCC_GPIOB_CLK_ENABLE();   /* PB0 */

    /* ── PA1 (SPI1_SCK): AF5, push-pull, high speed ──────────── */
    GPIOA->MODER   &= ~GPIO_MODER_MODE1;
    GPIOA->MODER   |=  GPIO_MODER_MODE1_1;           /* 10 = AF          */
    GPIOA->OTYPER  &= ~GPIO_OTYPER_OT1;              /* push-pull        */
    GPIOA->OSPEEDR |=  GPIO_OSPEEDR_OSPEED1;         /* high speed       */
    GPIOA->PUPDR   &= ~GPIO_PUPDR_PUPD1;             /* no pull          */
    GPIOA->AFR[0]  &= ~GPIO_AFRL_AFSEL1;
    GPIOA->AFR[0]  |=  (5U << GPIO_AFRL_AFSEL1_Pos); /* AF5 = SPI1       */

    /* ── PA6 (SPI1_MISO): AF5, push-pull ─────────────────────── */
    GPIOA->MODER   &= ~GPIO_MODER_MODE6;
    GPIOA->MODER   |=  GPIO_MODER_MODE6_1;           /* 10 = AF          */
    GPIOA->OTYPER  &= ~GPIO_OTYPER_OT6;
    GPIOA->PUPDR   &= ~GPIO_PUPDR_PUPD6;
    GPIOA->AFR[0]  &= ~GPIO_AFRL_AFSEL6;
    GPIOA->AFR[0]  |=  (5U << GPIO_AFRL_AFSEL6_Pos); /* AF5 = SPI1       */

    /* ── PA7 (SPI1_MOSI): AF5, push-pull ─────────────────────── */
    GPIOA->MODER   &= ~GPIO_MODER_MODE7;
    GPIOA->MODER   |=  GPIO_MODER_MODE7_1;           /* 10 = AF          */
    GPIOA->OTYPER  &= ~GPIO_OTYPER_OT7;
    GPIOA->PUPDR   &= ~GPIO_PUPDR_PUPD7;
    GPIOA->AFR[0]  &= ~GPIO_AFRL_AFSEL7;
    GPIOA->AFR[0]  |=  (5U << GPIO_AFRL_AFSEL7_Pos); /* AF5 = SPI1       */

    /* ── PA4 (CS): output push-pull, start HIGH ───────────────── */
    GPIOA->MODER  &= ~GPIO_MODER_MODE4;
    GPIOA->MODER  |=  GPIO_MODER_MODE4_0;            /* 01 = output      */
    GPIOA->OTYPER &= ~GPIO_OTYPER_OT4;
    GPIOA->PUPDR  &= ~GPIO_PUPDR_PUPD4;
    GPIOA->BSRR    =  (1U << 4);                     /* set PA4 = HIGH   */

    /* ── PB0 (CONVST): output push-pull, start HIGH ──────────── */
    GPIOB->MODER  &= ~GPIO_MODER_MODE0;
    GPIOB->MODER  |=  GPIO_MODER_MODE0_0;            /* 01 = output      */
    GPIOB->OTYPER &= ~GPIO_OTYPER_OT0;
    GPIOB->PUPDR  &= ~GPIO_PUPDR_PUPD0;
    GPIOB->BSRR    =  (1U << 0);                     /* set PB0 = HIGH   */
}

/*-------------------------------------------------------------------------
 * function : AD7091R_Init( )
 * INs      : hspi - pointer to the HAL SPI handle (must be SPI1)
 * OUTs     : AD7091R_Status - AD7091R_OK on success, AD7091R_ERR_INIT on
 *            a bad handle
 * action   : idle CS/CONVST high, wait for the 2.5 V reference to settle,
 *            clear FRXTH for 12-bit frames, and run the mandatory software
 *            reset.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
AD7091R_Status AD7091R_Init(SPI_HandleTypeDef *hspi)
{
    if (hspi == NULL || hspi->Instance != SPI1) {
        return AD7091R_ERR_INIT;
    }

    /* Make sure CS and CONVST start high (idle) */
    cs_high();
    convst_high();

    /* Wait for internal 2.5 V reference to settle (datasheet: 50 ms) */
    HAL_Delay(60);

    /*
     * Safety: ensure FRXTH is cleared for 12-bit frames.
     * FRXTH=1 triggers RXNE at 8-bit (quarter FIFO) which would
     * fire too early for a 12-bit frame.  CubeMX should set this
     * correctly, but we verify here.
     */
    hspi->Instance->CR2 &= ~SPI_CR2_FRXTH;

    /* Mandatory software reset */
    software_reset();

    /* Small settling delay after reset */
    HAL_Delay(1);

    return AD7091R_OK;
}

/*-------------------------------------------------------------------------
 * function : AD7091R_ReadRaw( )
 * INs      : hspi    - pointer to the HAL SPI handle
 *            raw_out - pointer to store the 12-bit result (0-4095)
 * OUTs     : AD7091R_Status - AD7091R_OK on success, AD7091R_ERR_SPI on
 *            a SPI transfer error
 * action   : trigger a conversion, pull CS low, clock out 12 bits over SPI,
 *            and store the masked 12-bit result.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
AD7091R_Status AD7091R_ReadRaw(SPI_HandleTypeDef *hspi, uint16_t *raw_out)
{
    uint16_t tx_dummy = 0x0000;
    uint16_t rx_data  = 0x0000;
    HAL_StatusTypeDef hal_status;

    /* Ensure CS is HIGH before starting conversion */
    cs_high();

    /* Trigger a conversion */
    start_conversion();

    /* Pull CS low — MSB (DB11) appears on SDO at this falling edge */
    cs_low();
    delay_us(1);        /* t12: ≥ 8 ns — 1 µs for margin */

    /*
     * Clock out 12 bits via SPI.
     * SPI is configured for 12-bit frames in CubeMX, so one
     * HAL_SPI_TransmitReceive call with size=1 gives exactly
     * 12 SCLK cycles.
     *
     * We send a dummy 0x0000 (MOSI is unused by the ADC).
     * The ADC clocks out DB11..DB0 on MISO.
     */
    hal_status = HAL_SPI_TransmitReceive(hspi,
                                         (uint8_t *)&tx_dummy,
                                         (uint8_t *)&rx_data,
                                         1,      /* 1 x 12-bit frame */
                                         10);    /* 10 ms timeout     */

    /* Pull CS back high */
    cs_high();

    if (hal_status != HAL_OK) {
        return AD7091R_ERR_SPI;
    }

    /* Mask to 12 bits (upper bits should be 0, but be safe) */
    *raw_out = rx_data & 0x0FFF;

    return AD7091R_OK;
}

/*-------------------------------------------------------------------------
 * function : AD7091R_ReadVoltage( )
 * INs      : hspi      - pointer to the HAL SPI handle
 *            volts_out - pointer to store the converted voltage
 * OUTs     : AD7091R_Status - AD7091R_OK on success, else the read error
 * action   : read the raw 12-bit code and scale it to a voltage using the
 *            reference and resolution.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
AD7091R_Status AD7091R_ReadVoltage(SPI_HandleTypeDef *hspi, float *volts_out)
{
    uint16_t raw;
    AD7091R_Status status;

    status = AD7091R_ReadRaw(hspi, &raw);
    if (status != AD7091R_OK) {
        return status;
    }

    *volts_out = (float)raw * AD7091R_VREF / (float)AD7091R_RESOLUTION;

    return AD7091R_OK;
}
