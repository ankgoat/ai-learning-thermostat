/*
 * thermistor.c
 *
 * See thermistor.h for the uncalibrated-placeholder notice on THERM_BETA.
 */

#include "thermistor.h"
#include <math.h>

float Thermistor_CodeToResistance(uint32_t code)
{
    if (code <= THERM_CODE_MIN || code >= THERM_CODE_MAX) {
        /* Open leg or saturated divider -- not a trustworthy reading. */
        return THERM_INVALID_R;
    }

    /* Ratiometric divider: R_ntc = R_FIXED * code / (FULLSCALE - code) */
    float r_ntc = THERM_R_FIXED_OHMS * (float)code /
                  (THERM_ADC_FULLSCALE - (float)code);

    return r_ntc;
}

float Thermistor_ConvertCode(uint32_t code)
{
    float r_ntc = Thermistor_CodeToResistance(code);

    if (r_ntc <= 0.0f) {
        return THERM_INVALID_C;
    }

    /* Beta equation: 1/T = 1/T0 + (1/BETA) * ln(R/R0) */
    float inv_t = (1.0f / THERM_T0_KELVIN) +
                  (1.0f / THERM_BETA) * logf(r_ntc / THERM_R0_OHMS);

    float t_kelvin = 1.0f / inv_t;
    float t_celsius = t_kelvin - 273.15f;

    return t_celsius;
}

float Thermistor_CalibrateBeta(float r1_ohms, float t1_celsius,
                                float r2_ohms, float t2_celsius)
{
    float t1_k = t1_celsius + 273.15f;
    float t2_k = t2_celsius + 273.15f;

    /* beta = ln(R1/R2) / (1/T1_K - 1/T2_K)
     *
     * NOTE: this function does NOT perform the sanity check described
     * in thermistor.h. The caller must verify that the calibration
     * points behave correctly (resistance falls as temperature rises)
     * before using this result. A physically-backwards pair of points
     * will still produce a numeric answer here -- it will just be
     * meaningless. Do not skip the manual check.
     */
    float beta = logf(r1_ohms / r2_ohms) / ((1.0f / t1_k) - (1.0f / t2_k));

    return beta;
}