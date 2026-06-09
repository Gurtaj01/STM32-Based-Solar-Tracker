/* USER CODE BEGIN Header */
/*************************************************************************
 * @file    : SolarTrackerAlgorithm.h
 * @brief   : Header for SolarTrackerAlgorithm.c file.
 *************************************************************************
 * INTEGRATION WITH NREL SPA (spa.c / spa.h)
 *
 * The SPA library outputs TWO azimuth fields. You MUST use the correct one:
 *   spa.azimuth_astro  — "westward from south"  --> USE THIS  (correct)
 *   spa.azimuth        — "eastward from north"  --> DO NOT USE THIS (wrong)
 *
 * The Zhang et al. paper uses a South-clockwise convention (gamma_s),
 * which is exactly what spa.azimuth_astro provides.
 *************************************************************************/
/* USER CODE END Header */

#ifndef SOLAR_TRACKER_H
#define SOLAR_TRACKER_H

#include <math.h>   // NAN, isnan

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Returned by SolarTracker_ComputeOmega() when the calculation is
 * indeterminate (Sun is aligned with the rotation axis).
 * Test with:  if (isnan(omega)) { ... }
 */
#define SOLAR_TRACKER_INVALID  (NAN)


/**
 * @brief  Initialise pre-computed axis constants.
 *         Must be called once before SolarTracker_ComputeOmega().
 *         Safe to call multiple times (idempotent).
 */
void  SolarTracker_Init(void);


/**
 * @brief  Compute the optimal panel rotation angle Omega.
 *
 * @param  solar_zenith_deg
 *         Solar zenith angle Z in degrees [0, 180].
 *         Source: (float)spa.zenith
 *
 * @param  solar_azimuth_deg
 *         Solar azimuth in degrees, South-clockwise convention:
 *         0   = Sun due South
 *         90  = Sun due West
 *         180 = Sun due North
 *         270 = Sun due East
 *         Source: (float)spa.azimuth_astro
 *         *** DO NOT pass spa.azimuth — that is a different convention ***
 *
 * @return Rotation angle Omega in degrees, or SOLAR_TRACKER_INVALID (NaN)
 *         if the Sun aligns with the rotation axis (indeterminate).
 *
 *         Sign convention (Zhang et al.):
 *         Negative = right-hand rotation from neutral
 *         Positive = left-hand  rotation from neutral
 */

float SolarTracker_ComputeOmega(float solar_zenith_deg, float solar_azimuth_deg);

#ifdef __cplusplus
}
#endif

#endif /* INC_SOLARTRACKERALGORITHM_H_ */
