/* USER CODE BEGIN Header */
/*************************************************************************
 * DS3231 Real-Time Clock Driver
 *************************************************************************
 * @file    : ds3231.c
 * @brief   : I2C driver for the DS3231 RTC — read/write date-time, OSF
 *            validity check, temperature read, and compile-time set.
 * authors  : Gurtaj Pannu (GP)
 *            Santiago Zaragoza (SZ)
 * date     : 6/7/2026
 * target   : NUCLEO-L4A6ZG
 *************************************************************************/
/* USER CODE END Header */

#include "ds3231.h"
#include <string.h>

#define DS3231_ADDR        (0x68 << 1)   // HAL wants 8-bit address
#define REG_TIME_START     0x00
#define REG_STATUS         0x0F
#define REG_TEMP_MSB       0x11

static I2C_HandleTypeDef *s_hi2c = NULL;

/* ── BCD helpers ──────────────────────────────────────────────── */
static uint8_t decToBcd(uint8_t v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }
static uint8_t bcdToDec(uint8_t v) { return (uint8_t)(((v >> 4) * 10) + (v & 0x0F)); }

/*-------------------------------------------------------------------------
 * function : DS3231_Begin( )
 * INs      : hi2c - pointer to the HAL I2C handle the RTC is on
 * OUTs     : HAL_StatusTypeDef - HAL_OK if handle non-NULL, else HAL_ERROR
 * action   : store the I2C handle for use by the other DS3231 functions.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
HAL_StatusTypeDef DS3231_Begin(I2C_HandleTypeDef *hi2c) {
    s_hi2c = hi2c;
    return (s_hi2c != NULL) ? HAL_OK : HAL_ERROR;
}

/*-------------------------------------------------------------------------
 * function : DS3231_GetDateTime( )
 * INs      : dt - pointer to a datetime struct to fill
 * OUTs     : HAL_StatusTypeDef - HAL_OK on success, else the I2C error
 * action   : read the 7 time/date registers and decode BCD into the struct
 *            (24-hour mode assumed, century flag ignored).
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
HAL_StatusTypeDef DS3231_GetDateTime(ds3231_datetime_t *dt) {
    if (!s_hi2c || !dt) return HAL_ERROR;

    uint8_t buf[7];
    HAL_StatusTypeDef res = HAL_I2C_Mem_Read(
        s_hi2c, DS3231_ADDR, REG_TIME_START, I2C_MEMADD_SIZE_8BIT, buf, 7, HAL_MAX_DELAY
    );
    if (res != HAL_OK) return res;

    dt->sec   = bcdToDec(buf[0] & 0x7F);
    dt->min   = bcdToDec(buf[1] & 0x7F);

    // 24-hour mode assumed
    dt->hour  = bcdToDec(buf[2] & 0x3F);

    dt->wday  = bcdToDec(buf[3] & 0x07);
    dt->mday  = bcdToDec(buf[4] & 0x3F);

    // Month register: bit7 = century flag; ignore it
    dt->month = bcdToDec(buf[5] & 0x1F);

    uint8_t yy = bcdToDec(buf[6]);
    dt->year = (uint16_t)(2000 + yy);

    return HAL_OK;
}

/*-------------------------------------------------------------------------
 * function : DS3231_ClearOSF( )
 * INs      : none
 * OUTs     : HAL_StatusTypeDef - HAL_OK on success, else the I2C error
 * action   : read the status register, clear the oscillator-stop flag
 *            (bit 7), and write it back.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
HAL_StatusTypeDef DS3231_ClearOSF(void) {
    if (!s_hi2c) return HAL_ERROR;

    uint8_t status = 0;
    HAL_StatusTypeDef res = HAL_I2C_Mem_Read(
        s_hi2c, DS3231_ADDR, REG_STATUS, I2C_MEMADD_SIZE_8BIT, &status, 1, HAL_MAX_DELAY
    );
    if (res != HAL_OK) return res;

    status &= ~(1u << 7); // clear OSF bit
    return HAL_I2C_Mem_Write(
        s_hi2c, DS3231_ADDR, REG_STATUS, I2C_MEMADD_SIZE_8BIT, &status, 1, HAL_MAX_DELAY
    );
}

/*-------------------------------------------------------------------------
 * function : DS3231_IsTimeValid( )
 * INs      : valid - pointer to a bool to receive the result
 * OUTs     : HAL_StatusTypeDef - HAL_OK on success, else the I2C error
 * action   : read the status register; set *valid true if the oscillator-
 *            stop flag (OSF, bit 7) is clear (time is trustworthy).
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
HAL_StatusTypeDef DS3231_IsTimeValid(bool *valid) {
    if (!s_hi2c || !valid) return HAL_ERROR;

    uint8_t status = 0;
    HAL_StatusTypeDef res = HAL_I2C_Mem_Read(
        s_hi2c, DS3231_ADDR, REG_STATUS, I2C_MEMADD_SIZE_8BIT, &status, 1, HAL_MAX_DELAY
    );
    if (res != HAL_OK) return res;

    // OSF bit7 = 1 means oscillator stop occurred => time not trustworthy
    *valid = ((status & (1u << 7)) == 0);
    return HAL_OK;
}

/*-------------------------------------------------------------------------
 * function : DS3231_SetDateTime( )
 * INs      : dt - pointer to the datetime to program into the RTC
 * OUTs     : HAL_StatusTypeDef - HAL_OK on success, else the I2C error
 * action   : encode the datetime to BCD, write the 7 time/date registers,
 *            then clear OSF so future boots treat the time as valid.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
HAL_StatusTypeDef DS3231_SetDateTime(const ds3231_datetime_t *dt) {
    if (!s_hi2c || !dt) return HAL_ERROR;

    uint8_t buf[7];
    uint16_t yy = (dt->year >= 2000) ? (dt->year - 2000) : dt->year;

    buf[0] = decToBcd(dt->sec);
    buf[1] = decToBcd(dt->min);
    buf[2] = decToBcd(dt->hour);    // 24-hour mode
    buf[3] = decToBcd(dt->wday);    // 1-7
    buf[4] = decToBcd(dt->mday);    // 1-31
    buf[5] = decToBcd(dt->month);   // 1-12
    buf[6] = decToBcd((uint8_t)yy); // 00-99

    HAL_StatusTypeDef res = HAL_I2C_Mem_Write(
        s_hi2c, DS3231_ADDR, REG_TIME_START, I2C_MEMADD_SIZE_8BIT, buf, 7, HAL_MAX_DELAY
    );
    if (res != HAL_OK) return res;

    // After setting a known-good time, clear OSF so future boots treat it as valid
    return DS3231_ClearOSF();
}

/*-------------------------------------------------------------------------
 * function : DS3231_ReadTempC_x100( )
 * INs      : temp_c_x100 - pointer to store temperature in °C × 100
 * OUTs     : HAL_StatusTypeDef - HAL_OK on success, else the I2C error
 * action   : read the 2 temperature registers (signed MSB, 0.25°C/LSB in
 *            the top 2 bits) and return the value scaled by 100.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
HAL_StatusTypeDef DS3231_ReadTempC_x100(int16_t *temp_c_x100) {
    if (!s_hi2c || !temp_c_x100) return HAL_ERROR;

    uint8_t t[2];
    HAL_StatusTypeDef res = HAL_I2C_Mem_Read(
        s_hi2c, DS3231_ADDR, REG_TEMP_MSB, I2C_MEMADD_SIZE_8BIT, t, 2, HAL_MAX_DELAY
    );
    if (res != HAL_OK) return res;

    // DS3231 temperature: MSB signed, LSB top 2 bits are quarters (0.25°C)
    int8_t msb = (int8_t)t[0];
    uint8_t frac = (t[1] >> 6) & 0x03; // 0..3 => 0, .25, .50, .75

    *temp_c_x100 = (int16_t)(msb * 100 + (int16_t)frac * 25);
    return HAL_OK;
}

/*-------------------------------------------------------------------------
 * function : monthStrToNum( )
 * INs      : m - 3-letter month abbreviation (e.g. from __DATE__)
 * OUTs     : uint8_t - month number 1-12 (defaults to 1 on no match)
 * action   : map a 3-character month string to its numeric month.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
static uint8_t monthStrToNum(const char *m)
{
    if      (strncmp(m, "Jan", 3) == 0) return 1;
    else if (strncmp(m, "Feb", 3) == 0) return 2;
    else if (strncmp(m, "Mar", 3) == 0) return 3;
    else if (strncmp(m, "Apr", 3) == 0) return 4;
    else if (strncmp(m, "May", 3) == 0) return 5;
    else if (strncmp(m, "Jun", 3) == 0) return 6;
    else if (strncmp(m, "Jul", 3) == 0) return 7;
    else if (strncmp(m, "Aug", 3) == 0) return 8;
    else if (strncmp(m, "Sep", 3) == 0) return 9;
    else if (strncmp(m, "Oct", 3) == 0) return 10;
    else if (strncmp(m, "Nov", 3) == 0) return 11;
    else if (strncmp(m, "Dec", 3) == 0) return 12;
    return 1;
}

/*-------------------------------------------------------------------------
 * function : DS3231_SetFromCompileTime( )
 * INs      : none
 * OUTs     : HAL_StatusTypeDef - HAL_OK on success, else the I2C error
 * action   : parse the compiler __DATE__ / __TIME__ strings and program
 *            the RTC with that timestamp (weekday set to a placeholder).
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
HAL_StatusTypeDef DS3231_SetFromCompileTime(void) {
    if (!s_hi2c) return HAL_ERROR;

    // Parse __TIME__ "hh:mm:ss"
    uint8_t hh = (uint8_t)((__TIME__[0]-'0')*10 + (__TIME__[1]-'0'));
    uint8_t mm = (uint8_t)((__TIME__[3]-'0')*10 + (__TIME__[4]-'0'));
    uint8_t ss = (uint8_t)((__TIME__[6]-'0')*10 + (__TIME__[7]-'0'));

    // Parse __DATE__ "Mmm dd yyyy"
    uint8_t month = monthStrToNum(__DATE__);
    uint8_t day = (uint8_t)((__DATE__[4] == ' ') ? (__DATE__[5]-'0')
                                                 : ((__DATE__[4]-'0')*10 + (__DATE__[5]-'0')));
    uint16_t year = (uint16_t)((__DATE__[7]-'0')*1000 + (__DATE__[8]-'0')*100
                             + (__DATE__[9]-'0')*10   + (__DATE__[10]-'0'));

    // Weekday is not derivable easily without extra code; set a placeholder (1=Mon-ish).
    // Your solar algorithm usually doesn't care about weekday.
    ds3231_datetime_t dt = {
        .sec = ss, .min = mm, .hour = hh,
        .wday = 1,
        .mday = day, .month = month, .year = year
    };

    return DS3231_SetDateTime(&dt);
}

/*-------------------------------------------------------------------------
 * function : DS3231_HW_Init( )
 * INs      : none
 * OUTs     : none
 * action   : enable the GPIOB clock and configure PB8 (I2C1_SCL) and
 *            PB9 (I2C1_SDA) as AF4 open-drain with pull-ups for I2C1.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
void DS3231_HW_Init(void)
{
    /* Enable GPIOB clock */
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PB8 (I2C1_SCL): AF4, open-drain, pull-up, high speed */
    GPIOB->MODER   &= ~GPIO_MODER_MODE8;
    GPIOB->MODER   |=  GPIO_MODER_MODE8_1;           /* 10 = AF          */
    GPIOB->OTYPER  |=  GPIO_OTYPER_OT8;              /* open-drain       */
    GPIOB->OSPEEDR |=  GPIO_OSPEEDR_OSPEED8;         /* high speed       */
    GPIOB->PUPDR   &= ~GPIO_PUPDR_PUPD8;
    GPIOB->PUPDR   |=  GPIO_PUPDR_PUPD8_0;           /* 01 = pull-up     */
    GPIOB->AFR[1]  &= ~GPIO_AFRH_AFSEL8;
    GPIOB->AFR[1]  |=  (4U << GPIO_AFRH_AFSEL8_Pos); /* AF4 = I2C1       */

    /* PB9 (I2C1_SDA): AF4, open-drain, pull-up, high speed */
    GPIOB->MODER   &= ~GPIO_MODER_MODE9;
    GPIOB->MODER   |=  GPIO_MODER_MODE9_1;           /* 10 = AF          */
    GPIOB->OTYPER  |=  GPIO_OTYPER_OT9;              /* open-drain       */
    GPIOB->OSPEEDR |=  GPIO_OSPEEDR_OSPEED9;         /* high speed       */
    GPIOB->PUPDR   &= ~GPIO_PUPDR_PUPD9;
    GPIOB->PUPDR   |=  GPIO_PUPDR_PUPD9_0;           /* 01 = pull-up     */
    GPIOB->AFR[1]  &= ~GPIO_AFRH_AFSEL9;
    GPIOB->AFR[1]  |=  (4U << GPIO_AFRH_AFSEL9_Pos); /* AF4 = I2C1       */
}
