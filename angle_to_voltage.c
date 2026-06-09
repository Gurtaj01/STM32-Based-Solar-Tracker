/* USER CODE BEGIN Header */
/*************************************************************************
 * Angle-to-Voltage Lookup
 *************************************************************************
 * @file    : angle_to_voltage.c
 * @brief   : Piecewise linear angle-to-voltage lookup for the actuator
 *            potentiometer, using 15 calibration points.
 * authors  : Gurtaj Pannu (GP)
 *            Santiago Zaragoza (SZ)
 * date     : 6/7/2026
 * target   : NUCLEO-L4A6ZG
 *************************************************************************
 * Calibration data (15 points):
 *   Volt    Degree
 *   0.350   -22.4
 *   0.480   -20.6
 *   0.680   -17.7
 *   0.880   -14.7
 *   1.080   -11.8
 *   1.288    -8.7
 *   1.480    -5.7
 *   1.697    -2.6
 *   1.910     0.5
 *   2.080     3.7
 *   2.310     7.0
 *   2.480    10.6
 *   2.680    14.1
 *   2.880    18.0
 *   3.000    21.7
 *************************************************************************/
/* USER CODE END Header */

#include "angle_to_voltage.h"

#define NUM_POINTS  15

/* Sorted by angle (ascending) */
static const float cal_angle[NUM_POINTS] = {
    -22.4f, -20.6f, -17.7f, -14.7f, -11.8f, -8.7f, -5.7f,
     -2.6f,   0.5f,   3.7f,   7.0f,  10.6f,  14.1f, 18.0f, 21.7f
};

static const float cal_volt[NUM_POINTS] = {
     0.350f, 0.480f, 0.680f, 0.880f, 1.080f, 1.288f, 1.480f,
     1.697f, 1.910f, 2.080f, 2.310f, 2.480f, 2.680f, 2.880f, 3.000f
};

/*-------------------------------------------------------------------------
 * function : angle_to_voltage( )
 * INs      : angle_deg - target angle in degrees (range: -22.4 to 21.7)
 * OUTs     : float - corresponding potentiometer voltage (0.35 to 3.0 V)
 * action   : convert angle to voltage via piecewise linear interpolation
 *            between calibration points; clamp out-of-range angles to the
 *            nearest endpoint.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
float angle_to_voltage(float angle_deg)
{
    /* Clamp below minimum */
    if (angle_deg <= cal_angle[0]) {
        return cal_volt[0];
    }

    /* Clamp above maximum */
    if (angle_deg >= cal_angle[NUM_POINTS - 1]) {
        return cal_volt[NUM_POINTS - 1];
    }

    /* Find the segment */
    for (int i = 0; i < NUM_POINTS - 1; i++) {
        if (angle_deg <= cal_angle[i + 1]) {
            /* Linear interpolation: v = v0 + (angle - a0) * (v1 - v0) / (a1 - a0) */
            float a0 = cal_angle[i];
            float a1 = cal_angle[i + 1];
            float v0 = cal_volt[i];
            float v1 = cal_volt[i + 1];

            return v0 + (angle_deg - a0) * (v1 - v0) / (a1 - a0);
        }
    }

    /* Should never reach here, but return max as fallback */
    return cal_volt[NUM_POINTS - 1];
}
