#ifndef __MADGWICK_H__
#define __MADGWICK_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================
 * Madgwick AHRS filter
 *
 * Implements the Madgwick orientation filter described in:
 *   "An efficient orientation filter for inertial and inertial/magnetic
 *    sensor arrays" - S.O.H. Madgwick, 2010.
 *
 * Input:  gyroscope (rad/s), accelerometer (any unit, normalized),
 *         magnetometer (any unit, normalized)
 * Output: quaternion + Euler angles (roll, pitch, yaw)
 *
 * This is a pure C implementation with no external dependencies
 * beyond <math.h>.
 * ======================================================================== */

typedef struct {
    float q0, q1, q2, q3;      /* Quaternion */
    float beta;                  /* Algorithm gain */
    float sample_freq_hz;        /* Sample frequency in Hz */
} Madgwick_Filter;

/* Initialize the filter. Typical beta values:
 *   0.033 for IMU only
 *   0.041 for IMU + magnetometer
 * Lower = more gyroscope trust, higher = more accel/mag trust.
 */
void Madgwick_Init(Madgwick_Filter *filter, float sample_freq_hz, float beta);

/* Full AHRS update: gyro (rad/s) + accel + mag */
void Madgwick_Update(Madgwick_Filter *filter,
                     float gx, float gy, float gz,
                     float ax, float ay, float az,
                     float mx, float my, float mz,
                     float dt);

/* IMU-only update: gyro (rad/s) + accel (no magnetometer) */
void Madgwick_UpdateIMU(Madgwick_Filter *filter,
                        float gx, float gy, float gz,
                        float ax, float ay, float az,
                        float dt);

/* Convert quaternion to Tait-Bryan angles in radians.
 * yaw:   rotation about Z axis,  [-pi,  pi]
 * pitch: rotation about X axis,  [-pi/2, pi/2]
 * roll:  rotation about Y axis,  [-pi,  pi]
 */
void Madgwick_ToEuler(const Madgwick_Filter *filter,
                      float *roll,
                      float *pitch,
                      float *yaw);

#ifdef __cplusplus
}
#endif

#endif /* __MADGWICK_H__ */
