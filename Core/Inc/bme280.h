/*
 * bme280.h  —  Minimal integer-only BME280 driver for STM32 HAL (I2C)
 *
 * Target board : NUCLEO-L4R5ZI, I2C1 on PB8(SCL)/PB9(SDA), Fast Mode 400 kHz
 * Sensor       : BME280 breakout at 7-bit address 0x77 (chip id 0x60)
 *
 * Compensation math is the Bosch reference fixed-point implementation:
 *   - temperature returned in 0.01 degC        (t_fine populated as a side effect)
 *   - pressure    returned in Q24.8 Pa         ( /256.0  = Pa )
 *   - humidity    returned in Q22.10 %RH        ( /1024.0 = %RH )
 *
 * CRITICAL ORDERING: BME280_ReadAll() calls temperature compensation FIRST so
 * that t_fine is fresh before pressure and humidity use it. Do not reorder.
 */
#ifndef BME280_H
#define BME280_H

#include <stdint.h>
#include "stm32l4xx_hal.h"

/* ---- Address --------------------------------------------------------------
 * 7-bit address. This breakout answers at 0x77. If a future part answers at
 * 0x76 instead, this is the ONE line to change.
 */
#define BME280_I2C_ADDR   (0x77)

/* ---- Register map --------------------------------------------------------- */
#define BME280_REG_ID          0xD0   /* reads 0x60 */
#define BME280_REG_RESET       0xE0
#define BME280_REG_CTRL_HUM    0xF2
#define BME280_REG_STATUS      0xF3
#define BME280_REG_CTRL_MEAS   0xF4
#define BME280_REG_CONFIG      0xF5
#define BME280_REG_PRESS_MSB   0xF7   /* burst read 8 bytes 0xF7..0xFE */
#define BME280_REG_CALIB00     0x88   /* 0x88..0xA1  (temp + press + H1) */
#define BME280_REG_CALIB26     0xE1   /* 0xE1..0xE7  (humidity)          */

#define BME280_CHIP_ID         0x60
#define BME280_RESET_WORD      0xB6

/* Bosch typedefs (kept verbatim so the reference math copies in cleanly) */
typedef int32_t  BME280_S32_t;
typedef uint32_t BME280_U32_t;
typedef int64_t  BME280_S64_t;

/* Factory calibration, parsed once at init */
typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2, dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
    uint8_t  dig_H1;
    int16_t  dig_H2;
    uint8_t  dig_H3;
    int16_t  dig_H4, dig_H5;
    int8_t   dig_H6;
    BME280_S32_t t_fine;   /* carries between T -> P/H comp */
} BME280_Calib;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t            addr7;   /* 7-bit, e.g. BME280_I2C_ADDR */
    BME280_Calib       cal;
} BME280;

/* Human-readable measurement */
typedef struct {
    float temperature_c;    /* degrees C   */
    float pressure_hpa;     /* hPa         */
    float humidity_rh;      /* %RH         */
} BME280_Reading;

/* ---- API ------------------------------------------------------------------ */
/* Returns HAL_OK on success. Verifies chip id, loads calibration, and
 * configures oversampling (writes ctrl_hum BEFORE ctrl_meas — mandatory). */
HAL_StatusTypeDef BME280_Init(BME280 *dev, I2C_HandleTypeDef *hi2c, uint8_t addr7);

/* One-shot: burst-reads raw ADC words, compensates T then P then H. */
HAL_StatusTypeDef BME280_ReadAll(BME280 *dev, BME280_Reading *out);

#endif /* BME280_H */