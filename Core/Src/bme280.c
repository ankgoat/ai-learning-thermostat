/*
 * bme280.c  —  Integer-only BME280 driver for STM32 HAL (I2C)
 * See bme280.h for the contract. Compensation is the Bosch reference math.
 */
#include "bme280.h"

#define BME280_TIMEOUT   100U   /* ms per I2C transaction */

/* ---- Low-level register helpers ------------------------------------------
 * HAL_I2C_Mem_* wants the 8-bit (shifted) address, hence (addr7 << 1).
 */
static HAL_StatusTypeDef reg_read(BME280 *dev, uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(dev->hi2c, (uint16_t)(dev->addr7 << 1), reg,
                            I2C_MEMADD_SIZE_8BIT, buf, len, BME280_TIMEOUT);
}

static HAL_StatusTypeDef reg_write(BME280 *dev, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(dev->hi2c, (uint16_t)(dev->addr7 << 1), reg,
                             I2C_MEMADD_SIZE_8BIT, &val, 1, BME280_TIMEOUT);
}

/* ---- Calibration load -----------------------------------------------------
 * Two blocks: 0x88..0xA1 (26 bytes: temp, press, and dig_H1) and
 * 0xE1..0xE7 (7 bytes: humidity). dig_H4/H5 are 12-bit values nibble-packed
 * across 0xE4/0xE5/0xE6 — the classic place to get it wrong, done explicitly
 * below.
 */
static HAL_StatusTypeDef load_calib(BME280 *dev)
{
    uint8_t a[26];   /* 0x88..0xA1 */
    uint8_t h[7];    /* 0xE1..0xE7 */
    HAL_StatusTypeDef st;

    st = reg_read(dev, BME280_REG_CALIB00, a, sizeof a);
    if (st != HAL_OK) return st;
    st = reg_read(dev, BME280_REG_CALIB26, h, sizeof h);
    if (st != HAL_OK) return st;

    BME280_Calib *c = &dev->cal;

    c->dig_T1 = (uint16_t)(a[1]  << 8 | a[0]);
    c->dig_T2 = (int16_t) (a[3]  << 8 | a[2]);
    c->dig_T3 = (int16_t) (a[5]  << 8 | a[4]);

    c->dig_P1 = (uint16_t)(a[7]  << 8 | a[6]);
    c->dig_P2 = (int16_t) (a[9]  << 8 | a[8]);
    c->dig_P3 = (int16_t) (a[11] << 8 | a[10]);
    c->dig_P4 = (int16_t) (a[13] << 8 | a[12]);
    c->dig_P5 = (int16_t) (a[15] << 8 | a[14]);
    c->dig_P6 = (int16_t) (a[17] << 8 | a[16]);
    c->dig_P7 = (int16_t) (a[19] << 8 | a[18]);
    c->dig_P8 = (int16_t) (a[21] << 8 | a[20]);
    c->dig_P9 = (int16_t) (a[23] << 8 | a[22]);
    /* a[24] is 0xA0, reserved; dig_H1 lives at 0xA1 = a[25] */
    c->dig_H1 = a[25];

    c->dig_H2 = (int16_t)(h[1] << 8 | h[0]);          /* 0xE1/0xE2 */
    c->dig_H3 = h[2];                                  /* 0xE3      */
    /* dig_H4 = [0xE4:11..4][0xE5:3..0]  (12-bit signed) */
    c->dig_H4 = (int16_t)((int8_t)h[3] << 4 | (h[4] & 0x0F));
    /* dig_H5 = [0xE6:11..4][0xE5:7..4]  (12-bit signed) */
    c->dig_H5 = (int16_t)((int8_t)h[5] << 4 | (h[4] >> 4));
    c->dig_H6 = (int8_t)h[6];                          /* 0xE7      */

    return HAL_OK;
}

/* ---- Bosch reference compensation ---------------------------------------- */

/* Temperature in 0.01 degC. MUST run first: populates t_fine. */
static BME280_S32_t compensate_T(BME280_Calib *c, BME280_S32_t adc_T)
{
    BME280_S32_t var1, var2, T;
    var1 = ((((adc_T >> 3) - ((BME280_S32_t)c->dig_T1 << 1))) *
            ((BME280_S32_t)c->dig_T2)) >> 11;
    var2 = (((((adc_T >> 4) - ((BME280_S32_t)c->dig_T1)) *
              ((adc_T >> 4) - ((BME280_S32_t)c->dig_T1))) >> 12) *
            ((BME280_S32_t)c->dig_T3)) >> 14;
    c->t_fine = var1 + var2;
    T = (c->t_fine * 5 + 128) >> 8;
    return T;
}

/* Pressure in Q24.8 Pa. Uses the 64-bit path (32-bit path overflows). */
static BME280_U32_t compensate_P(BME280_Calib *c, BME280_S32_t adc_P)
{
    BME280_S64_t var1, var2, p;
    var1 = ((BME280_S64_t)c->t_fine) - 128000;
    var2 = var1 * var1 * (BME280_S64_t)c->dig_P6;
    var2 = var2 + ((var1 * (BME280_S64_t)c->dig_P5) << 17);
    var2 = var2 + (((BME280_S64_t)c->dig_P4) << 35);
    var1 = ((var1 * var1 * (BME280_S64_t)c->dig_P3) >> 8) +
           ((var1 * (BME280_S64_t)c->dig_P2) << 12);
    var1 = (((((BME280_S64_t)1) << 47) + var1)) * ((BME280_S64_t)c->dig_P1) >> 33;
    if (var1 == 0) return 0;   /* avoid div-by-zero */
    p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((BME280_S64_t)c->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((BME280_S64_t)c->dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((BME280_S64_t)c->dig_P7) << 4);
    return (BME280_U32_t)p;
}

/* Humidity in Q22.10 %RH. */
static BME280_U32_t compensate_H(BME280_Calib *c, BME280_S32_t adc_H)
{
    BME280_S32_t v = (c->t_fine - ((BME280_S32_t)76800));
    v = (((((adc_H << 14) - (((BME280_S32_t)c->dig_H4) << 20) -
           (((BME280_S32_t)c->dig_H5) * v)) + ((BME280_S32_t)16384)) >> 15) *
         (((((((v * ((BME280_S32_t)c->dig_H6)) >> 10) *
             (((v * ((BME280_S32_t)c->dig_H3)) >> 11) + ((BME280_S32_t)32768))) >> 10) +
            ((BME280_S32_t)2097152)) * ((BME280_S32_t)c->dig_H2) + 8192) >> 14));
    v = (v - (((((v >> 15) * (v >> 15)) >> 7) * ((BME280_S32_t)c->dig_H1)) >> 4));
    v = (v < 0 ? 0 : v);
    v = (v > 419430400 ? 419430400 : v);
    return (BME280_U32_t)(v >> 12);
}

/* ---- Public API ----------------------------------------------------------- */

HAL_StatusTypeDef BME280_Init(BME280 *dev, I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
    HAL_StatusTypeDef st;
    uint8_t id = 0;

    dev->hi2c  = hi2c;
    dev->addr7 = addr7;

    st = reg_read(dev, BME280_REG_ID, &id, 1);
    if (st != HAL_OK) return st;
    if (id != BME280_CHIP_ID) return HAL_ERROR;   /* not a BME280 */

    /* soft reset, then wait for NVM copy to finish */
    st = reg_write(dev, BME280_REG_RESET, BME280_RESET_WORD);
    if (st != HAL_OK) return st;
    HAL_Delay(10);

    st = load_calib(dev);
    if (st != HAL_OK) return st;

    /* ctrl_hum MUST be written before ctrl_meas or humidity oversampling
     * never latches (reads a constant). osrs_h = x1. */
    st = reg_write(dev, BME280_REG_CTRL_HUM, 0x01);
    if (st != HAL_OK) return st;

    /* config: t_sb=0.5ms (000), filter off (000), spi3w off -> 0x00 */
    st = reg_write(dev, BME280_REG_CONFIG, 0x00);
    if (st != HAL_OK) return st;

    /* ctrl_meas: osrs_t=x1 (001), osrs_p=x1 (001), mode=normal (11) = 0x27 */
    st = reg_write(dev, BME280_REG_CTRL_MEAS, 0x27);
    if (st != HAL_OK) return st;

    HAL_Delay(10);   /* let the first conversion complete */
    return HAL_OK;
}

HAL_StatusTypeDef BME280_ReadAll(BME280 *dev, BME280_Reading *out)
{
    uint8_t d[8];
    HAL_StatusTypeDef st = reg_read(dev, BME280_REG_PRESS_MSB, d, sizeof d);
    if (st != HAL_OK) return st;

    /* 20-bit press/temp, 16-bit hum */
    BME280_S32_t adc_P = ((BME280_S32_t)d[0] << 12) | ((BME280_S32_t)d[1] << 4) | (d[2] >> 4);
    BME280_S32_t adc_T = ((BME280_S32_t)d[3] << 12) | ((BME280_S32_t)d[4] << 4) | (d[5] >> 4);
    BME280_S32_t adc_H = ((BME280_S32_t)d[6] << 8)  |  (BME280_S32_t)d[7];

    /* ORDER MATTERS: T first (sets t_fine), then P and H. */
    BME280_S32_t T = compensate_T(&dev->cal, adc_T);   /* 0.01 degC   */
    BME280_U32_t P = compensate_P(&dev->cal, adc_P);   /* Q24.8 Pa    */
    BME280_U32_t H = compensate_H(&dev->cal, adc_H);   /* Q22.10 %RH  */

    out->temperature_c = (float)T / 100.0f;
    out->pressure_hpa  = ((float)P / 256.0f) / 100.0f;  /* Pa -> hPa */
    out->humidity_rh   = (float)H / 1024.0f;
    return HAL_OK;
}