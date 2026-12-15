/**
 * @file att_madgwick.c
 * @brief Madgwick AHRS attitude estimator implementation.
 */

#include "att_madgwick.h"
#include "att_madgwick_priv.h"
#include "csc_port.h"
#include <math.h>
#include <string.h>

#if CSC_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

#define RAD_TO_DEG (180.0f / 3.14159265358979323846f)

static inline float clampf(float val, float min_val, float max_val)
{
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}

static csc_status_t att_madgwick_setup_instance(struct att_madgwick_t *ahrs,
                                                const att_madgwick_config_t *config)
{
    if (!CSC_ISFINITE(config->sample_period_s) || config->sample_period_s <= 0.0f) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!CSC_ISFINITE(config->beta) || config->beta < 0.0f) {
        return CSC_ERR_INVALID_ARG;
    }

    ahrs->sample_period_s = config->sample_period_s;
    ahrs->beta = (config->beta == 0.0f) ? ATT_MADGWICK_DEFAULT_BETA : config->beta;

    /* Default zero-initialized remap to identity (+X, +Y, +Z). */
    if (config->remap.x_axis.sign == 0 &&
        config->remap.y_axis.sign == 0 &&
        config->remap.z_axis.sign == 0) {
        ahrs->remap.x_axis = (att_madgwick_axis_rule_t){ ATT_MADGWICK_AXIS_X, 1 };
        ahrs->remap.y_axis = (att_madgwick_axis_rule_t){ ATT_MADGWICK_AXIS_Y, 1 };
        ahrs->remap.z_axis = (att_madgwick_axis_rule_t){ ATT_MADGWICK_AXIS_Z, 1 };
    } else {
        ahrs->remap = config->remap;
    }

    ahrs->q.q0 = 1.0f;
    ahrs->q.q1 = 0.0f;
    ahrs->q.q2 = 0.0f;
    ahrs->q.q3 = 0.0f;
    ahrs->fault_flags = CSC_FAULT_NONE;
    ahrs->is_initialized = true;
    return CSC_OK;
}

csc_status_t att_madgwick_init(att_madgwick_storage_t *storage,
                               const att_madgwick_config_t *config,
                               att_madgwick_handle_t *ret_ahrs)
{
    if (storage == NULL || config == NULL || ret_ahrs == NULL) {
        return CSC_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct att_madgwick_t *ahrs = (struct att_madgwick_t *)(void *)storage->bytes;
    ahrs->owns_struct = false;

    const csc_status_t status = att_madgwick_setup_instance(ahrs, config);
    if (status != CSC_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_ahrs = ahrs;
    return CSC_OK;
}

csc_status_t att_madgwick_deinit(att_madgwick_handle_t ahrs)
{
    if (ahrs == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }
    ahrs->is_initialized = false;
    return CSC_OK;
}

#if CSC_ENABLE_DYNAMIC_ALLOC
csc_status_t att_madgwick_create(const att_madgwick_config_t *config, att_madgwick_handle_t *ret_ahrs)
{
    if (config == NULL || ret_ahrs == NULL) {
        return CSC_ERR_INVALID_ARG;
    }

    struct att_madgwick_t *ahrs = (struct att_madgwick_t *)calloc(1u, sizeof(struct att_madgwick_t));
    if (ahrs == NULL) {
        return CSC_ERR_NO_MEM;
    }

    ahrs->owns_struct = true;
    const csc_status_t status = att_madgwick_setup_instance(ahrs, config);
    if (status != CSC_OK) {
        free(ahrs);
        return status;
    }

    *ret_ahrs = ahrs;
    return CSC_OK;
}

csc_status_t att_madgwick_destroy(att_madgwick_handle_t ahrs)
{
    if (ahrs == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!ahrs->owns_struct) {
        return CSC_ERR_INVALID_STATE;
    }
    ahrs->is_initialized = false;
    free(ahrs);
    return CSC_OK;
}
#endif

csc_status_t att_madgwick_reset(att_madgwick_handle_t ahrs)
{
    if (ahrs == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    ahrs->q.q0 = 1.0f;
    ahrs->q.q1 = 0.0f;
    ahrs->q.q2 = 0.0f;
    ahrs->q.q3 = 0.0f;
    ahrs->fault_flags = CSC_FAULT_NONE;

    return CSC_OK;
}

csc_status_t att_madgwick_get_fault_flags(att_madgwick_handle_t ahrs, csc_fault_flags_t *out_flags)
{
    if (ahrs == NULL || out_flags == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    *out_flags = ahrs->fault_flags;
    return CSC_OK;
}

csc_status_t att_madgwick_clear_fault_flags(att_madgwick_handle_t ahrs)
{
    if (ahrs == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    ahrs->fault_flags = CSC_FAULT_NONE;
    return CSC_OK;
}

att_madgwick_status_t att_madgwick_remap_vector(const att_madgwick_axis_remap_t *remap,
                                                const float in_vec[3],
                                                float out_vec[3])
{
    if (remap == NULL || in_vec == NULL || out_vec == NULL) {
        return ATT_MADGWICK_ERR_INVALID_ARG;
    }

    const att_madgwick_axis_rule_t rules[3] = {
        remap->x_axis,
        remap->y_axis,
        remap->z_axis
    };

    for (int i = 0; i < 3; ++i) {
        const int src = (int)rules[i].source_axis;
        if (src < 0 || src > 2) {
            return ATT_MADGWICK_ERR_INVALID_ARG;
        }
        const float s = (rules[i].sign < 0) ? -1.0f : 1.0f;
        out_vec[i] = s * in_vec[src];
    }

    return ATT_MADGWICK_OK;
}

att_madgwick_status_t att_madgwick_update_6dof(att_madgwick_handle_t ahrs,
                                               float gx, float gy, float gz,
                                               float ax, float ay, float az)
{
    if (ahrs == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }
    if (!CSC_ISFINITE(gx) || !CSC_ISFINITE(gy) || !CSC_ISFINITE(gz) ||
        !CSC_ISFINITE(ax) || !CSC_ISFINITE(ay) || !CSC_ISFINITE(az)) {
        ahrs->fault_flags |= CSC_FAULT_NON_FINITE_INPUT;
        csc_port_notify_fault("att_madgwick", ahrs->fault_flags);
        return CSC_ERR_NON_FINITE;
    }

    const float raw_gyro[3] = { gx, gy, gz };
    const float raw_accel[3] = { ax, ay, az };
    float body_gyro[3];
    float body_accel[3];

    att_madgwick_remap_vector(&ahrs->remap, raw_gyro, body_gyro);
    att_madgwick_remap_vector(&ahrs->remap, raw_accel, body_accel);

    gx = body_gyro[0];
    gy = body_gyro[1];
    gz = body_gyro[2];
    ax = body_accel[0];
    ay = body_accel[1];
    az = body_accel[2];

    float q0 = ahrs->q.q0;
    float q1 = ahrs->q.q1;
    float q2 = ahrs->q.q2;
    float q3 = ahrs->q.q3;

    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    /* Skip accelerometer correction during free-fall (near-zero norm) to avoid dividing by zero. */
    const float accel_norm_sq = ax * ax + ay * ay + az * az;
    if (accel_norm_sq > 1e-6f) {
        const float recip_accel_norm = 1.0f / sqrtf(accel_norm_sq);
        ax *= recip_accel_norm;
        ay *= recip_accel_norm;
        az *= recip_accel_norm;

        const float _2q0 = 2.0f * q0;
        const float _2q1 = 2.0f * q1;
        const float _2q2 = 2.0f * q2;
        const float _2q3 = 2.0f * q3;
        const float _4q0 = 4.0f * q0;
        const float _4q1 = 4.0f * q1;
        const float _4q2 = 4.0f * q2;
        const float _8q1 = 8.0f * q1;
        const float _8q2 = 8.0f * q2;
        const float q0q0 = q0 * q0;
        const float q1q1 = q1 * q1;
        const float q2q2 = q2 * q2;
        const float q3q3 = q3 * q3;

        float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
        float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
        float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
        float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

        const float s_norm_sq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
        if (s_norm_sq > 1e-8f) {
            const float recip_s_norm = 1.0f / sqrtf(s_norm_sq);
            s0 *= recip_s_norm;
            s1 *= recip_s_norm;
            s2 *= recip_s_norm;
            s3 *= recip_s_norm;

            qDot0 -= ahrs->beta * s0;
            qDot1 -= ahrs->beta * s1;
            qDot2 -= ahrs->beta * s2;
            qDot3 -= ahrs->beta * s3;
        }
    }

    const float dt = ahrs->sample_period_s;
    q0 += qDot0 * dt;
    q1 += qDot1 * dt;
    q2 += qDot2 * dt;
    q3 += qDot3 * dt;

    const float q_norm_sq = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
    if (q_norm_sq > 1e-8f) {
        const float recip_q_norm = 1.0f / sqrtf(q_norm_sq);
        ahrs->q.q0 = q0 * recip_q_norm;
        ahrs->q.q1 = q1 * recip_q_norm;
        ahrs->q.q2 = q2 * recip_q_norm;
        ahrs->q.q3 = q3 * recip_q_norm;
    }

    return ATT_MADGWICK_OK;
}

att_madgwick_status_t att_madgwick_update_9dof(att_madgwick_handle_t ahrs,
                                               float gx, float gy, float gz,
                                               float ax, float ay, float az,
                                               float mx, float my, float mz)
{
    if (ahrs == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }
    if (!CSC_ISFINITE(gx) || !CSC_ISFINITE(gy) || !CSC_ISFINITE(gz) ||
        !CSC_ISFINITE(ax) || !CSC_ISFINITE(ay) || !CSC_ISFINITE(az) ||
        !CSC_ISFINITE(mx) || !CSC_ISFINITE(my) || !CSC_ISFINITE(mz)) {
        ahrs->fault_flags |= CSC_FAULT_NON_FINITE_INPUT;
        csc_port_notify_fault("att_madgwick", ahrs->fault_flags);
        return CSC_ERR_NON_FINITE;
    }

    const float raw_gyro[3] = { gx, gy, gz };
    const float raw_accel[3] = { ax, ay, az };
    const float raw_mag[3] = { mx, my, mz };
    float body_gyro[3], body_accel[3], body_mag[3];

    att_madgwick_remap_vector(&ahrs->remap, raw_gyro, body_gyro);
    att_madgwick_remap_vector(&ahrs->remap, raw_accel, body_accel);
    att_madgwick_remap_vector(&ahrs->remap, raw_mag, body_mag);

    gx = body_gyro[0]; gy = body_gyro[1]; gz = body_gyro[2];
    ax = body_accel[0]; ay = body_accel[1]; az = body_accel[2];
    mx = body_mag[0]; my = body_mag[1]; mz = body_mag[2];

    const float mag_norm_sq = mx * mx + my * my + mz * mz;
    if (mag_norm_sq < 1e-6f) {
        return att_madgwick_update_6dof(ahrs, gx, gy, gz, ax, ay, az);
    }

    float q0 = ahrs->q.q0;
    float q1 = ahrs->q.q1;
    float q2 = ahrs->q.q2;
    float q3 = ahrs->q.q3;

    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    /* Skip accelerometer correction during free-fall (near-zero norm) to avoid dividing by zero. */
    const float accel_norm_sq = ax * ax + ay * ay + az * az;
    if (accel_norm_sq > 1e-6f) {
        const float recip_accel_norm = 1.0f / sqrtf(accel_norm_sq);
        ax *= recip_accel_norm;
        ay *= recip_accel_norm;
        az *= recip_accel_norm;

        const float recip_mag_norm = 1.0f / sqrtf(mag_norm_sq);
        mx *= recip_mag_norm;
        my *= recip_mag_norm;
        mz *= recip_mag_norm;

        const float _2q0mx = 2.0f * q0 * mx;
        const float _2q0my = 2.0f * q0 * my;
        const float _2q0mz = 2.0f * q0 * mz;
        const float _2q1mx = 2.0f * q1 * mx;
        const float _2q0 = 2.0f * q0;
        const float _2q1 = 2.0f * q1;
        const float _2q2 = 2.0f * q2;
        const float _2q3 = 2.0f * q3;
        const float _2q0q2 = 2.0f * q0 * q2;
        const float _2q2q3 = 2.0f * q2 * q3;
        const float q0q0 = q0 * q0;
        const float q0q1 = q0 * q1;
        const float q0q2 = q0 * q2;
        const float q0q3 = q0 * q3;
        const float q1q1 = q1 * q1;
        const float q1q2 = q1 * q2;
        const float q1q3 = q1 * q3;
        const float q2q2 = q2 * q2;
        const float q2q3 = q2 * q3;
        const float q3q3 = q3 * q3;

        const float hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
        const float hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
        const float _2bx = sqrtf(hx * hx + hy * hy);
        const float _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
        const float _4bx = 2.0f * _2bx;
        const float _4bz = 2.0f * _2bz;

        float s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax) + _2q1 * (2.0f * q0q1 + _2q2q3 - ay) - _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        float s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax) + _2q0 * (2.0f * q0q1 + _2q2q3 - ay) - 4.0f * q1 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az) + _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        float s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax) + _2q3 * (2.0f * q0q1 + _2q2q3 - ay) - 4.0f * q2 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az) + (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        float s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax) + _2q2 * (2.0f * q0q1 + _2q2q3 - ay) + (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

        const float s_norm_sq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
        if (s_norm_sq > 1e-8f) {
            const float recip_s_norm = 1.0f / sqrtf(s_norm_sq);
            s0 *= recip_s_norm;
            s1 *= recip_s_norm;
            s2 *= recip_s_norm;
            s3 *= recip_s_norm;

            qDot0 -= ahrs->beta * s0;
            qDot1 -= ahrs->beta * s1;
            qDot2 -= ahrs->beta * s2;
            qDot3 -= ahrs->beta * s3;
        }
    }

    const float dt = ahrs->sample_period_s;
    q0 += qDot0 * dt;
    q1 += qDot1 * dt;
    q2 += qDot2 * dt;
    q3 += qDot3 * dt;

    const float q_norm_sq = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
    if (q_norm_sq > 1e-8f) {
        const float recip_q_norm = 1.0f / sqrtf(q_norm_sq);
        ahrs->q.q0 = q0 * recip_q_norm;
        ahrs->q.q1 = q1 * recip_q_norm;
        ahrs->q.q2 = q2 * recip_q_norm;
        ahrs->q.q3 = q3 * recip_q_norm;
    }

    return ATT_MADGWICK_OK;
}

att_madgwick_status_t att_madgwick_get_quaternion(att_madgwick_handle_t ahrs, att_madgwick_quaternion_t *q)
{
    if (ahrs == NULL || q == NULL) {
        return ATT_MADGWICK_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return ATT_MADGWICK_ERR_INVALID_STATE;
    }

    *q = ahrs->q;
    return ATT_MADGWICK_OK;
}

att_madgwick_status_t att_madgwick_get_euler_rad(att_madgwick_handle_t ahrs, att_madgwick_euler_t *euler)
{
    if (ahrs == NULL || euler == NULL) {
        return ATT_MADGWICK_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return ATT_MADGWICK_ERR_INVALID_STATE;
    }

    const float q0 = ahrs->q.q0;
    const float q1 = ahrs->q.q1;
    const float q2 = ahrs->q.q2;
    const float q3 = ahrs->q.q3;

    const float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
    const float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    euler->roll = atan2f(sinr_cosp, cosr_cosp);

    /* Clamp sin(pitch) to [-1, 1] so rounding noise near +/-90 deg never produces NaN from asinf(). */
    const float sinp = 2.0f * (q0 * q2 - q3 * q1);
    euler->pitch = asinf(clampf(sinp, -1.0f, 1.0f));

    const float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
    const float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    euler->yaw = atan2f(siny_cosp, cosy_cosp);

    return ATT_MADGWICK_OK;
}

att_madgwick_status_t att_madgwick_get_euler_deg(att_madgwick_handle_t ahrs, att_madgwick_euler_t *euler)
{
    if (euler == NULL) {
        return ATT_MADGWICK_ERR_INVALID_ARG;
    }

    att_madgwick_status_t status = att_madgwick_get_euler_rad(ahrs, euler);
    if (status != ATT_MADGWICK_OK) {
        return status;
    }

    euler->roll *= RAD_TO_DEG;
    euler->pitch *= RAD_TO_DEG;
    euler->yaw *= RAD_TO_DEG;

    return ATT_MADGWICK_OK;
}
