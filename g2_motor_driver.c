/* USER CODE BEGIN Header */
/*************************************************************************
 * Pololu G2 High-Power Motor Driver 18v25
 *************************************************************************
 * @file    : g2_motor_driver.c
 * @brief   : Self-contained driver for the Pololu G2 18v25 H-bridge.
 *            Configures GPIO + TIM2 CH1 PWM internally (no .ioc needed).
 *            Sign-magnitude operation: PWM controls speed, DIR direction.
 * authors  : Gurtaj Pannu (GP)
 *            Santiago Zaragoza (SZ)
 * date     : 6/7/2026
 * target   : NUCLEO-L4A6ZG
 *************************************************************************
 * Ordering invariant:
 *   DIR is written before the compare register to prevent a glitch where
 *   the motor briefly drives in the wrong direction at the new speed.
 *   When braking (output == 0), PWM is zeroed first to cut power before
 *   changing DIR.
 *************************************************************************/
/* USER CODE END Header */

#include "g2_motor_driver.h"

/* ── Module-level state ───────────────────────────────────────── */
static uint32_t g2_arr;

/*
 * PWM frequency target: ~20 kHz
 * APB1 timer clock = SYSCLK = 4 MHz (MSI, no PLL)
 * PSC = 0, ARR = 199 → 4,000,000 / (199+1) = 20,000 Hz
 */
#define G2_TIM_PSC  0U
#define G2_TIM_ARR  199U

/*
 * Minimum duty percentage to overcome actuator static friction.
 * Below this, the motor stalls but still draws current.
 * Adjust based on your actuator — test to find the lowest value that moves it.
 */
#define G2_MIN_DUTY  20U

/* ── Public API ───────────────────────────────────────────────── */

/*-------------------------------------------------------------------------
 * function : G2_Init( )
 * INs      : none
 * OUTs     : none
 * action   : enable GPIOA/GPIOC/TIM2 clocks, configure PA0 as TIM2_CH1
 *            (AF1 PWM), PC0 (DIR) and PC1 (SLP) as outputs, PC2 (FLT) as
 *            pull-up input, set up TIM2 for ~20 kHz PWM, start at 0% duty.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
void G2_Init(void)
{
    /* ── Enable clocks ────────────────────────────────────────── */
    __HAL_RCC_GPIOA_CLK_ENABLE();   /* PA0: PWM */
    __HAL_RCC_GPIOC_CLK_ENABLE();   /* PC0: DIR, PC1: SLP, PC2: FLT */
    __HAL_RCC_TIM2_CLK_ENABLE();    /* TIM2 peripheral */

    /* ── PA0: TIM2_CH1 alternate function push-pull (AF1) ─────── */
    GPIOA->MODER   &= ~GPIO_MODER_MODE0;
    GPIOA->MODER   |=  GPIO_MODER_MODE0_1;           /* 10 = AF          */
    GPIOA->OTYPER  &= ~GPIO_OTYPER_OT0;              /* push-pull        */
    GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED0;         /* low speed        */
    GPIOA->PUPDR   &= ~GPIO_PUPDR_PUPD0;             /* no pull          */
    GPIOA->AFR[0]  &= ~GPIO_AFRL_AFSEL0;
    GPIOA->AFR[0]  |=  (1U << GPIO_AFRL_AFSEL0_Pos); /* AF1 = TIM2       */

    /* ── PC0 (DIR): output push-pull, start LOW ───────────────── */
    GPIOC->MODER  &= ~GPIO_MODER_MODE0;
    GPIOC->MODER  |=  GPIO_MODER_MODE0_0;            /* 01 = output      */
    GPIOC->OTYPER &= ~GPIO_OTYPER_OT0;
    GPIOC->PUPDR  &= ~GPIO_PUPDR_PUPD0;
    GPIOC->BSRR    =  (1U << (0 + 16));              /* reset PC0 = LOW  */

    /* ── PC1 (SLP): output push-pull, start HIGH (awake) ──────── */
    GPIOC->MODER  &= ~GPIO_MODER_MODE1;
    GPIOC->MODER  |=  GPIO_MODER_MODE1_0;            /* 01 = output      */
    GPIOC->OTYPER &= ~GPIO_OTYPER_OT1;
    GPIOC->PUPDR  &= ~GPIO_PUPDR_PUPD1;
    GPIOC->BSRR    =  (1U << 1);                     /* set PC1 = HIGH   */

    /* ── PC2 (FLT): input with pull-up ────────────────────────── */
    GPIOC->MODER  &= ~GPIO_MODER_MODE2;              /* 00 = input       */
    GPIOC->PUPDR  &= ~GPIO_PUPDR_PUPD2;
    GPIOC->PUPDR  |=  GPIO_PUPDR_PUPD2_0;            /* 01 = pull-up     */

    /* ── TIM2 base: PSC=0, ARR=199 → ~20 kHz ─────────────────── */
    TIM2->CR1   = 0;                                  /* stop timer       */
    TIM2->PSC   = G2_TIM_PSC;
    TIM2->ARR   = G2_TIM_ARR;
    TIM2->EGR   = TIM_EGR_UG;                        /* load PSC/ARR     */

    /* ── TIM2 CH1: PWM mode 1, preload enabled ───────────────── */
    TIM2->CCMR1 &= ~(TIM_CCMR1_OC1M | TIM_CCMR1_CC1S);
    TIM2->CCMR1 |=  (6U << TIM_CCMR1_OC1M_Pos);     /* PWM mode 1       */
    TIM2->CCMR1 |=  TIM_CCMR1_OC1PE;                 /* preload enable   */
    TIM2->CCER  |=  TIM_CCER_CC1E;                    /* enable CH1 output*/
    TIM2->CCR1   =  0;                                /* 0% duty (stopped)*/

    /* Enable auto-reload preload and start timer */
    TIM2->CR1  |=  TIM_CR1_ARPE;
    TIM2->CR1  |=  TIM_CR1_CEN;

    g2_arr = G2_TIM_ARR;
}

/*-------------------------------------------------------------------------
 * function : G2_SetOutput( )
 * INs      : output - signed drive value, -100 (full reverse) to
 *            +100 (full forward); near-zero brakes
 * OUTs     : none
 * action   : clamp output, set DIR for sign, enforce minimum duty, and
 *            write the PWM compare register (DIR set before PWM).
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
void G2_SetOutput(float output)
{
    /* Clamp to [-100, +100] */
    if (output > 100.0f)  output = 100.0f;
    if (output < -100.0f) output = -100.0f;

    /* Too small to move anything → brake */
    if (output > -0.1f && output < 0.1f) {
        TIM2->CCR1 = 0;
        GPIOC->BSRR = (1U << (0 + 16));              /* DIR = LOW        */
        return;
    }

    /* Set direction first, then PWM (DIR-before-PWM invariant) */
    uint32_t duty;
    if (output > 0.0f) {
        GPIOC->BSRR = (1U << 0);                     /* DIR = HIGH       */
        duty = (uint32_t)(output * (float)g2_arr / 100.0f);
    } else {
        GPIOC->BSRR = (1U << (0 + 16));              /* DIR = LOW        */
        duty = (uint32_t)(-output * (float)g2_arr / 100.0f);
    }

    /* Enforce minimum duty so actuator actually moves */
    uint32_t min_duty = (G2_MIN_DUTY * g2_arr) / 100U;
    if (duty < min_duty) duty = min_duty;

    TIM2->CCR1 = duty;
}

/*-------------------------------------------------------------------------
 * function : G2_Stop( )
 * INs      : none
 * OUTs     : none
 * action   : brake the motor (PWM 0%, DIR low) by calling G2_SetOutput(0).
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
void G2_Stop(void)
{
    G2_SetOutput(0);
}

/*-------------------------------------------------------------------------
 * function : G2_Sleep( )
 * INs      : none
 * OUTs     : none
 * action   : stop the motor, then drive SLP (PC1) low to enter the
 *            driver's low-power sleep mode.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
void G2_Sleep(void)
{
    G2_Stop();
    GPIOC->BSRR = (1U << (1 + 16));                  /* SLP = LOW        */
}

/*-------------------------------------------------------------------------
 * function : G2_Wake( )
 * INs      : none
 * OUTs     : none
 * action   : drive SLP (PC1) high to wake the driver, wait ~1 ms to settle.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
void G2_Wake(void)
{
    GPIOC->BSRR = (1U << 1);                         /* SLP = HIGH       */
    HAL_Delay(1);
}

/*-------------------------------------------------------------------------
 * function : G2_IsFault( )
 * INs      : none
 * OUTs     : bool - true if a fault is active (FLT pin low), else false
 * action   : read the FLT pin (PC2), which is active-low open-drain.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
bool G2_IsFault(void)
{
    return !(GPIOC->IDR & GPIO_IDR_ID2);             /* FLT active LOW   */
}
