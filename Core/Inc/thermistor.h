/*
 * thermistor.h
 *
 * NTC thermistor conversion driver for the analog front end.
 * Ratiometric divider: R_FIXED (top) + NTC (bottom, R2 slot) -> ADC (PA4/IN9).
 *
 * *** CALIBRATION STATUS: SINGLE-POINT CALIBRATED, NOMINAL BETA. ***
 * R0/T0 are anchored to a real measured point: at a settled room
 * temperature of 22.8 C (cross-checked against the BME280 reading at
 * the same instant), the divider produced code 48650, which with the
 * measured fixed resistor (9910 ohms) implies R_ntc = 28579 ohms.
 * Those are the R0/T0 constants below -- so the absolute reading is
 * correct at room temperature and accurate in its neighborhood.
 *
 * THERM_BETA remains the datasheet-nominal 3950. A valid TWO-point beta
 * fit was not performed, because the only available reference (BME280)
 * does not experience the same temperature as the bead when the bead is
 * finger-warmed -- so the slope is nominal, not measured. Readings far
 * from room temperature are therefore indicative, not validated. A
 * proper two-point cal requires soaking BOTH sensors in the same
 * changing thermal environment (see Thermistor_CalibrateBeta notes).
 */

#ifndef THERMISTOR_H
#define THERMISTOR_H

#include <stdint.h>

/* ---- ADC / divider configuration ---- */
/* main.c's MX_ADC1_Init uses ADC_OVERSAMPLING_RATIO_256 with a 4-bit
 * right shift (see the ADC_BURST_N comment block in main.c): raw 12-bit
 * conversions (max 4095) are summed 256x (max 1,048,320) then shifted
 * right by 4 (>>4, i.e. /16), giving a max output code of ~65520.
 * Traw_mean is already in this oversampled/shifted domain, NOT raw
 * 12-bit -- so fullscale here must be 65520, not 4095. If the ADC
 * oversampling ratio or right-shift is ever changed in CubeMX, this
 * value must be recomputed to match. */
#define THERM_ADC_FULLSCALE     65520.0f

/* Fixed top resistor in the divider, ohms. MEASURED value (direct DMM
 * leg-to-leg): nominal 10k part read 9910 ohms. Using the measured
 * value, not 10000, so the ratiometric resistance is accurate. */
#define THERM_R_FIXED_OHMS      9910.0f

/* ---- Guard bands (open-leg / saturated divider detection) ---- */
/* If code is at or below MIN, or at or above MAX, the divider is
 * railed (open circuit or short) and the reading is not trustworthy.
 * Scaled to the same ~0.24% margin as the original 12-bit bounds
 * (10/4095 and 4085/4095), just expressed in the 65520 code space. */
#define THERM_CODE_MIN          160
#define THERM_CODE_MAX          65360

/* ---- Beta-equation constants ---- */
/* Datasheet-nominal slope. NOT a two-point measured fit -- see the
 * calibration-status block in the file header for why. Sets the slope
 * of the R->T curve away from the anchor point. */
#define THERM_BETA              3950.0f

/* Reference point (T0, R0): the single-point room-temperature anchor.
 * R0 = R_fixed * code / (fullscale - code) at code=48650 => 28579 ohms,
 * measured at T0 = 22.8 C (BME280 cross-check). The R->T curve passes
 * exactly through this point by construction. */
#define THERM_R0_OHMS           28579.0f   /* ohms at T0 */
#define THERM_T0_KELVIN         295.95f    /* 22.8 C */

/* Sentinel values */
#define THERM_INVALID_R         (-1.0f)
#define THERM_INVALID_C         (-999.0f)

/*
 * Thermistor_CodeToResistance
 *   Converts a raw ADC code (ratiometric divider) to NTC resistance in ohms.
 *   Returns THERM_INVALID_R if code is outside [THERM_CODE_MIN, THERM_CODE_MAX].
 */
float Thermistor_CodeToResistance(uint32_t code);

/*
 * Thermistor_ConvertCode
 *   Converts a raw ADC code directly to temperature in Celsius using the
 *   beta equation. Returns THERM_INVALID_C if the underlying resistance
 *   conversion failed (open leg / saturated divider).
 */
float Thermistor_ConvertCode(uint32_t code);

/*
 * Thermistor_CalibrateBeta
 *   Two-point calibration helper: beta = ln(R1/R2) / (1/T1_K - 1/T2_K)
 *   Pass two (resistance, temperature_C) pairs measured at different
 *   known temperatures (e.g. against the BME280 as reference).
 *
 *   SANITY CHECK (do this before trusting any fit result): in this
 *   divider topology, ADC code must FALL as temperature RISES. If your
 *   two calibration points show resistance increasing with temperature,
 *   the part or the setup is bad -- discard the fit, do not use it.
 *
 *   Returns the fitted beta value. Caller is responsible for the
 *   sanity check above before writing the result back into THERM_BETA.
 */
float Thermistor_CalibrateBeta(float r1_ohms, float t1_celsius,
                                float r2_ohms, float t2_celsius);

#endif /* THERMISTOR_H */