/* USER CODE BEGIN Header */
/*************************************************************************
 * Single-Axis Solar Panel Rotation Angle Calculator
 *************************************************************************
 * @file    : SolarTrackerAlgorithm.c
 * @brief   : Computes the optimal single-axis panel rotation angle Omega
 *            from solar zenith and azimuth, using the vector-based formula
 *            from Zhang et al., Solar Energy 302 (2025) 114015.
 * authors  : Gurtaj Pannu (GP)
 *            Santiago Zaragoza (SZ)
 * date     : 6/7/2026
 * target   : NUCLEO-L4A6ZG
 *************************************************************************
 * Configuration = Arbitrary Case:
 *   beta_prime  = 60.0 deg  (axis tilt; paper uses horizontal = 90 deg)
 *   gamma_prime = 145.0 deg (axis azimuth; South-clockwise)
 *   beta_A      = 90.0 deg  (panel is parallel to the rotation axis)
 *
 * OUTPUT:
 *   Omega — the angle (degrees) the panel should rotate from its neutral
 *   position. Negative = right-hand rotation, Positive = left-hand.
 *************************************************************************/
/* USER CODE END Header */

#include "SolarTrackerAlgorithm.h"
#include <math.h>

// Configuration Constants
#define BETA_PRIME_DEG    60.0f   // Axis tilt angle (paper convention: horizontal = 90)
#define GAMMA_PRIME_DEG  145.0f   // Axis azimuth angle (degrees, South-clockwise)
#define BETA_A_DEG        90.0f   // Panel tilt relative to axis (90 = parallel)

// Internal helpers
#define DEG2RAD(x)  ((x) * (float)M_PI / 180.0f)
#define RAD2DEG(x)  ((x) * 180.0f / (float)M_PI)

// 3-element float vector
typedef struct { float x, y, z; } Vec3;

// Dot product
static inline float vec3_dot(Vec3 a, Vec3 b) {
    return a.x*b.x + a.y*b.y + a.z*b.z;
}

// Cross product: result = a x b
static inline Vec3 vec3_cross(Vec3 a, Vec3 b) {
    Vec3 r;
    r.x = a.y*b.z - a.z*b.y;
    r.y = a.z*b.x - a.x*b.z;
    r.z = a.x*b.y - a.y*b.x;
    return r;
}

// Normalize a vector; returns zero-vector on degenerate input
static inline Vec3 vec3_normalize(Vec3 v) {
    float mag = sqrtf(vec3_dot(v, v));
    if (mag < 1e-9f) {
        Vec3 zero = {0.0f, 0.0f, 0.0f};
        return zero;
    }

    Vec3 r = { v.x/mag, v.y/mag, v.z/mag };
    return r;
}

/* -------------------------------------------------------------------------
 * Pre-computed constant vectors (computed once at startup)
 *
 * A    — unit vector defining the orientation of the rotation axis (Eq. 2)
 *        A = [ -sin(b')*sin(g'),  -sin(b')*cos(g'),  cos(b') ]
 *
 * A_NO — unit normal of the panel at its neutral (Omega=0) position (Eq. 3)
 *        A_NO = [ cos(b')*sin(g'),  cos(b')*cos(g'),  sin(b') ]
 *
 * With b'=60 deg, g'=180 deg:
 *   sin(60)=0.8660, cos(60)=0.5, sin(180)=0, cos(180)=-1
 *   A    = [ 0,       0.8660,  0.5  ]
 *   A_NO = [ 0,      -0.5,     0.8660 ]
 * ------------------------------------------------------------------------- */

static Vec3 s_A;    			//axis unit vector
static Vec3 s_ANO;  			// neutral-position normal
static int  s_initialized = 0;

// Initialize pre-computed constants. Call once before any tracking.

/*-------------------------------------------------------------------------
 * function : SolarTracker_Init( )
 * INs      : none
 * OUTs     : none
 * action   : pre-compute the axis unit vector A (Eq. 2) and the neutral-
 *            position panel normal A_NO (Eq. 3) from the configured axis
 *            tilt and azimuth; mark the module initialized.
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
void SolarTracker_Init(void) {
    float bp  = DEG2RAD(BETA_PRIME_DEG);
    float gp  = DEG2RAD(GAMMA_PRIME_DEG);

    // Eq. (2) — axis vector A
    s_A.x = -sinf(bp) * sinf(gp);
    s_A.y = -sinf(bp) * cosf(gp);
    s_A.z =  cosf(bp);

    // Eq. (3) — neutral-position normal A_NO
    s_ANO.x = cosf(bp) * sinf(gp);
    s_ANO.y = cosf(bp) * cosf(gp);
    s_ANO.z = sinf(bp);

    s_initialized = 1;
}

/* -------------------------------------------------------------------------
 * Main calculation
 * ------------------------------------------------------------------------- */

/**
 * @brief  Compute the optimal panel rotation angle "Omega".
 *
 * @param  solar_zenith_deg   Solar zenith angle Z   (degrees, 0–180)
 * @param  solar_azimuth_deg  Solar azimuth angle γ_s (degrees, South-clockwise)
 *
 * @return Omega in degrees.
 *         SOLAR_TRACKER_INVALID (NaN) if the Sun is behind the panel axis
 *         plane (||A x S|| ≈ 0 — Sun aligned with rotation axis).
 *
 * Sign convention (from paper):
 *   Negative Omega = right-hand rotation from neutral (East).
 *   Positive Omega = left-hand  rotation from neutral (West).
 *   Essentially saying morning is negative, afternoon is positive.
 */

/*-------------------------------------------------------------------------
 * function : SolarTracker_ComputeOmega( )
 * INs      : solar_zenith_deg  - solar zenith angle Z (degrees, 0-180)
 *            solar_azimuth_deg - solar azimuth gamma_s (degrees,
 *                                South-clockwise; use spa.azimuth_astro)
 * OUTs     : float - rotation angle Omega in degrees; negative = morning
 *            (right-hand), positive = afternoon (left-hand);
 *            SOLAR_TRACKER_INVALID (NaN) if Sun aligns with the axis
 * action   : build the Sun unit vector, cross with the axis vector to get
 *            the panel normal, then compute the signed rotation angle from
 *            neutral via the Zhang et al. vector formula (Eq. 1-10).
 * authors  : Gurtaj Pannu and Santiago Zaragoza
 * date     : 6/7/2026
 *-------------------------------------------------------------------------*/
float SolarTracker_ComputeOmega(float solar_zenith_deg, float solar_azimuth_deg)
{
    // 0. Guard

	if (!s_initialized) {
        SolarTracker_Init();
    }

    float Z  = DEG2RAD(solar_zenith_deg);
    float gs = DEG2RAD(solar_azimuth_deg);


    // 1. (Eq. 1) Sun unit vector S -> S = [-sin(Z)*sin(gs), -sin(Z)*cos(gs), cos(Z)]

    Vec3 S;
    S.x = -sinf(Z) * sinf(gs);
    S.y = -sinf(Z) * cosf(gs);
    S.z = cosf(Z);


    // 2. (Eq. 2) V = normalize (A x S); V = perpendicular to both axis and sun direction

    Vec3 AxS = vec3_cross(s_A, S);
    float mag = sqrtf(vec3_dot(AxS, AxS));

    if (mag < 1e-9f) {
        // Sun is aligned with the rotation axis — indeterminate.
        return SOLAR_TRACKER_INVALID;
    }

    Vec3 V = { AxS.x/mag, AxS.y/mag, AxS.z/mag };


    /* ------------------------------------------------------------------ */
    /* 3.  Panel normal P via Rodrigues' rotation formula  (Eq. 5)        */
    /*     P = A*cos(bA) + (V x A)*sin(bA)                                */
    /*                                                                    */
    /*     With beta_A = 90 deg:  cos(90)=0, sin(90)=1                    */
    /*     Therefore:  P = V x A                                          */
    /*                                                                    */
    /*     P is also equal to A_N (Eq. 8) when beta_A = 90 deg, so we     */
    /*     compute it once and use it for both roles.                     */
    /*                                                                    */
    /*     (Optional verification — panel geometry):                      */
    /*     beta_panel  = acos(P.z)         — panel tilt  (Eq. 6)          */
    /*     gamma_panel = atan2(-P.x, -P.y) — panel azimuth (Eq. 7)        */
    /* ------------------------------------------------------------------ */

    /* ------------------------------------------------------------------ */
    /* 4 & 5.  A_N — rotated axis normal = panel normal P  (Eqs. 5, 8)    */
    /*     A_N = V x A                                                    */
    /* ------------------------------------------------------------------ */

    Vec3 AN = vec3_cross(V, s_A);


    /* ------------------------------------------------------------------ */
    /* 6.  Rotation angle Omega  (Eq. 10 — Fortran SIGN form)             */
    /*                                                                    */
    /*     Omega = SIGN( acos(A_NO . A_N),  -(A_NO x A_N) . A )           */
    /*                                                                    */
    /*     Fortran SIGN(a,b) = |a| * sign(b), which in C is copysignf.    */
    /* ------------------------------------------------------------------ */

    float dot_ANO_AN = vec3_dot(s_ANO, AN);

    // Clamp to [-1,1] to guard against floating-point rounding errors
    if (dot_ANO_AN >  1.0f) dot_ANO_AN =  1.0f;
    if (dot_ANO_AN < -1.0f) dot_ANO_AN = -1.0f;

    float angle_rad = acosf(dot_ANO_AN);         	 // always >= 0

    Vec3  cross_ANO_AN = vec3_cross(s_ANO, AN);
    float sign_val = -vec3_dot(cross_ANO_AN, s_A);   // -(A_NO x A_N).A

    float omega_rad = copysignf(angle_rad, sign_val);
    return RAD2DEG(omega_rad);
    }
