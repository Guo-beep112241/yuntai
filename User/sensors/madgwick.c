#include "madgwick.h"

#include <math.h>

void Madgwick_Init(Madgwick_Filter *filter, float sample_freq_hz, float beta)
{
    if (filter == NULL) {
        return;
    }

    filter->q0 = 1.0f;
    filter->q1 = 0.0f;
    filter->q2 = 0.0f;
    filter->q3 = 0.0f;

    filter->beta = beta;
    filter->sample_freq_hz = sample_freq_hz;
}

static float inv_sqrt(float x)
{
    /*
     * Fast inverse square-root approximation. For the Madgwick filter this
     * is acceptable and saves a full sqrtf + division per iteration.
     */
    if (x > 0.0f) {
        return 1.0f / sqrtf(x);
    }
    return 1.0f;
}

void Madgwick_Update(Madgwick_Filter *filter,
                     float gx, float gy, float gz,
                     float ax, float ay, float az,
                     float mx, float my, float mz,
                     float dt)
{
    float recip_norm;
    float s0, s1, s2, s3;
    float q_dot0, q_dot1, q_dot2, q_dot3;
    float hx, hy;
    float _2q0mx, _2q0my, _2q0mz, _2q1mx, _2bx, _2bz, _4bx, _4bz;
    float _2q0, _2q1, _2q2, _2q3;
    float _2q0q2, _2q2q3;
    float q0q0, q0q1, q0q2, q0q3, q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;

    float q0 = filter->q0;
    float q1 = filter->q1;
    float q2 = filter->q2;
    float q3 = filter->q3;

    if ((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)) {
        return;
    }

    /* Normalise accelerometer */
    recip_norm = inv_sqrt(ax * ax + ay * ay + az * az);
    ax *= recip_norm;
    ay *= recip_norm;
    az *= recip_norm;

    /* Normalise magnetometer */
    if ((mx == 0.0f) && (my == 0.0f) && (mz == 0.0f)) {
        Madgwick_UpdateIMU(filter, gx, gy, gz, ax, ay, az, dt);
        return;
    }

    recip_norm = inv_sqrt(mx * mx + my * my + mz * mz);
    mx *= recip_norm;
    my *= recip_norm;
    mz *= recip_norm;

    /* Auxiliary variables */
    _2q0mx = 2.0f * q0 * mx;
    _2q0my = 2.0f * q0 * my;
    _2q0mz = 2.0f * q0 * mz;
    _2q1mx = 2.0f * q1 * mx;

    _2q0 = 2.0f * q0;
    _2q1 = 2.0f * q1;
    _2q2 = 2.0f * q2;
    _2q3 = 2.0f * q3;

    _2q0q2 = 2.0f * q0 * q2;
    _2q2q3 = 2.0f * q2 * q3;

    q0q0 = q0 * q0;
    q0q1 = q0 * q1;
    q0q2 = q0 * q2;
    q0q3 = q0 * q3;
    q1q1 = q1 * q1;
    q1q2 = q1 * q2;
    q1q3 = q1 * q3;
    q2q2 = q2 * q2;
    q2q3 = q2 * q3;
    q3q3 = q3 * q3;

    /* Reference direction of Earth's magnetic field */
    hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 +
         mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 -
         mx * q2q2 - mx * q3q3;
    hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 +
         _2q1mx * q2 - my * q1q1 + my * q2q2 +
         _2q2 * mz * q3 - my * q3q3;

    _2bx = sqrtf(hx * hx + hy * hy);
    _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 +
           _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 -
           mz * q2q2 + mz * q3q3;
    _4bx = 2.0f * _2bx;
    _4bz = 2.0f * _2bz;

    /* Gradient descent algorithm corrective step */
    s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax) +
          _2q1 * (2.0f * q0q1 + _2q2q3 - ay) -
          _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) +
                        _2bz * (q1q3 - q0q2) - mx) +
         (-_2bx * q3 + _2bz * q1) *
         (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
          _2bx * q2 * (_2bx * (q0q2 + q1q3) +
                        _2bz * (0.5f - q1q1 - q2q2) - mz);

    s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax) +
         _2q0 * (2.0f * q0q1 + _2q2q3 - ay) -
         4.0f * q1 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - ax) +
          _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) +
                        _2bz * (q1q3 - q0q2) - mx) +
         (_2bx * q2 + _2bz * q0) *
         (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
         (_2bx * q3 - _4bz * q1) *
         (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

    s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax) +
          _2q3 * (2.0f * q0q1 + _2q2q3 - ay) -
         4.0f * q2 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - ax) +
         (-_4bx * q2 - _2bz * q0) *
         (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
         (_2bx * q1 + _2bz * q3) *
         (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
         (_2bx * q0 - _4bz * q2) *
         (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

    s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax) +
         _2q2 * (2.0f * q0q1 + _2q2q3 - ay) +
         (-_4bx * q3 + _2bz * q1) *
         (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
         (-_2bx * q0 + _2bz * q2) *
         (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
          _2bx * q1 * (_2bx * (q0q2 + q1q3) +
                        _2bz * (0.5f - q1q1 - q2q2) - mz);

    /* Normalise step magnitude */
    recip_norm = inv_sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    s0 *= recip_norm;
    s1 *= recip_norm;
    s2 *= recip_norm;
    s3 *= recip_norm;

    /* Compute rate of change of quaternion */
    q_dot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) - filter->beta * s0;
    q_dot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy) - filter->beta * s1;
    q_dot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx) - filter->beta * s2;
    q_dot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx) - filter->beta * s3;

    /* Integrate */
    q0 += q_dot0 * dt;
    q1 += q_dot1 * dt;
    q2 += q_dot2 * dt;
    q3 += q_dot3 * dt;

    /* Normalise quaternion */
    recip_norm = inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    filter->q0 = q0 * recip_norm;
    filter->q1 = q1 * recip_norm;
    filter->q2 = q2 * recip_norm;
    filter->q3 = q3 * recip_norm;
}

void Madgwick_UpdateIMU(Madgwick_Filter *filter,
                        float gx, float gy, float gz,
                        float ax, float ay, float az,
                        float dt)
{
    float recip_norm;
    float s0, s1, s2, s3;
    float q_dot0, q_dot1, q_dot2, q_dot3;
    float _2q0, _2q1, _2q2, _2q3;
    float _4q0, _4q1, _4q2;
    float _8q1, _8q2;
    float q0q0, q1q1, q2q2, q3q3;

    float q0 = filter->q0;
    float q1 = filter->q1;
    float q2 = filter->q2;
    float q3 = filter->q3;

    if ((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)) {
        return;
    }

    /* Normalise accelerometer */
    recip_norm = inv_sqrt(ax * ax + ay * ay + az * az);
    ax *= recip_norm;
    ay *= recip_norm;
    az *= recip_norm;

    /* Auxiliary variables */
    _2q0 = 2.0f * q0;
    _2q1 = 2.0f * q1;
    _2q2 = 2.0f * q2;
    _2q3 = 2.0f * q3;
    _4q0 = 4.0f * q0;
    _4q1 = 4.0f * q1;
    _4q2 = 4.0f * q2;
    _8q1 = 8.0f * q1;
    _8q2 = 8.0f * q2;

    q0q0 = q0 * q0;
    q1q1 = q1 * q1;
    q2q2 = q2 * q2;
    q3q3 = q3 * q3;

    /* Gradient descent algorithm corrective step */
    s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 -
         _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 +
         _4q1 * az;
    s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 -
         _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 +
         _4q2 * az;
    s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 -
         _2q2 * ay;

    /* Normalise step magnitude */
    recip_norm = inv_sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    s0 *= recip_norm;
    s1 *= recip_norm;
    s2 *= recip_norm;
    s3 *= recip_norm;

    /* Compute rate of change of quaternion */
    q_dot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) - filter->beta * s0;
    q_dot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy) - filter->beta * s1;
    q_dot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx) - filter->beta * s2;
    q_dot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx) - filter->beta * s3;

    /* Integrate */
    q0 += q_dot0 * dt;
    q1 += q_dot1 * dt;
    q2 += q_dot2 * dt;
    q3 += q_dot3 * dt;

    /* Normalise quaternion */
    recip_norm = inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    filter->q0 = q0 * recip_norm;
    filter->q1 = q1 * recip_norm;
    filter->q2 = q2 * recip_norm;
    filter->q3 = q3 * recip_norm;
}

void Madgwick_ToEuler(const Madgwick_Filter *filter,
                      float *roll,
                      float *pitch,
                      float *yaw)
{
    float q0, q1, q2, q3;

    if (filter == NULL) {
        return;
    }

    q0 = filter->q0;
    q1 = filter->q1;
    q2 = filter->q2;
    q3 = filter->q3;

    if (roll != NULL) {
        *roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
                       1.0f - 2.0f * (q1 * q1 + q2 * q2));
    }

    if (pitch != NULL) {
        float sin_pitch = 2.0f * (q0 * q2 - q3 * q1);
        if (sin_pitch > 1.0f) {
            sin_pitch = 1.0f;
        } else if (sin_pitch < -1.0f) {
            sin_pitch = -1.0f;
        }
        *pitch = asinf(sin_pitch);
    }

    if (yaw != NULL) {
        *yaw = atan2f(2.0f * (q0 * q3 + q1 * q2),
                      1.0f - 2.0f * (q2 * q2 + q3 * q3));
    }
}
