/**
 * @file att_madgwick.h
 * @brief Madgwick AHRS orientation estimator (6-DOF IMU and 9-DOF MARG).
 *
 * Estimates 3D orientation by integrating angular velocity from a gyroscope and
 * correcting drift with accelerometer (gravity) and optional magnetometer
 * (heading) measurements via gradient descent.
 *
 * Units and conventions:
 *   - Gyroscope (gx, gy, gz): [rad/s]
 *   - Accelerometer (ax, ay, az): [m/s^2] or normalized [g]
 *   - Magnetometer (mx, my, mz): [uT] or normalized
 *   - sample_period_s (dt): [s] (> 0); beta: dimensionless gain (>= 0, 0 defaults to 0.1)
 *   - Quaternion layout: [q0, q1, q2, q3] = [w, x, y, z] (unit norm)
 *   - Euler angles: intrinsic ZYX aerospace convention [rad] or [deg]
 *     (roll around X, pitch in [-pi/2, pi/2] around Y, yaw around Z)
 */

#pragma once

#include "csc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ATT_MADGWICK_STORAGE_BYTES 96u
#define ATT_MADGWICK_DEFAULT_BETA  0.1f

#define ATT_MADGWICK_CONFIG_DEFAULT(dt_s) \
    {                                     \
        .sample_period_s = (dt_s)         \
    }

/* Backward-compatibility aliases for v0.1 callers. */
typedef csc_status_t att_madgwick_status_t;
#define ATT_MADGWICK_OK                CSC_OK
#define ATT_MADGWICK_ERR_INVALID_ARG   CSC_ERR_INVALID_ARG
#define ATT_MADGWICK_ERR_INVALID_STATE CSC_ERR_INVALID_STATE
#define ATT_MADGWICK_ERR_NO_MEM        CSC_ERR_NO_MEM

/* Caller-owned opaque storage for static instantiation. */
typedef struct {
    union {
        void *align_ptr;
        csc_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[ATT_MADGWICK_STORAGE_BYTES];
} att_madgwick_storage_t;

typedef enum {
    ATT_MADGWICK_AXIS_X = 0,
    ATT_MADGWICK_AXIS_Y = 1,
    ATT_MADGWICK_AXIS_Z = 2
} att_madgwick_axis_t;

typedef struct {
    att_madgwick_axis_t source_axis; /**< Source sensor axis (0=X, 1=Y, 2=Z) */
    int8_t sign;                     /**< Sign multiplier (+1 or -1) */
} att_madgwick_axis_rule_t;

typedef struct {
    att_madgwick_axis_rule_t x_axis; /**< Mapping to body X */
    att_madgwick_axis_rule_t y_axis; /**< Mapping to body Y */
    att_madgwick_axis_rule_t z_axis; /**< Mapping to body Z */
} att_madgwick_axis_remap_t;

typedef struct {
    float q0; /**< Scalar w */
    float q1; /**< Vector x */
    float q2; /**< Vector y */
    float q3; /**< Vector z */
} att_madgwick_quaternion_t;

typedef struct {
    float roll;  /**< Roll around body X [rad or deg] */
    float pitch; /**< Pitch around body Y [rad or deg] */
    float yaw;   /**< Yaw around body Z [rad or deg] */
} att_madgwick_euler_t;

typedef struct {
    float sample_period_s;             /**< Sampling period [s] (> 0, mandatory) */
    float beta;                        /**< Filter gain (> 0; 0 defaults to 0.1) */
    att_madgwick_axis_remap_t remap;   /**< Axis remapping (all-zero defaults to +X, +Y, +Z) */
} att_madgwick_config_t;

typedef struct att_madgwick_t *att_madgwick_handle_t;

csc_status_t att_madgwick_init(att_madgwick_storage_t *storage,
                               const att_madgwick_config_t *config,
                               att_madgwick_handle_t *ret_ahrs);

csc_status_t att_madgwick_deinit(att_madgwick_handle_t ahrs);

#if CSC_ENABLE_DYNAMIC_ALLOC
csc_status_t att_madgwick_create(const att_madgwick_config_t *config, att_madgwick_handle_t *ret_ahrs);
csc_status_t att_madgwick_destroy(att_madgwick_handle_t ahrs);
#endif

csc_status_t att_madgwick_reset(att_madgwick_handle_t ahrs);
csc_status_t att_madgwick_get_fault_flags(att_madgwick_handle_t ahrs, csc_fault_flags_t *out_flags);
csc_status_t att_madgwick_clear_fault_flags(att_madgwick_handle_t ahrs);

csc_status_t att_madgwick_remap_vector(const att_madgwick_axis_remap_t *remap,
                                       const float in_vec[3],
                                       float out_vec[3]);

csc_status_t att_madgwick_update_6dof(att_madgwick_handle_t ahrs,
                                      float gx, float gy, float gz,
                                      float ax, float ay, float az);

csc_status_t att_madgwick_update_9dof(att_madgwick_handle_t ahrs,
                                      float gx, float gy, float gz,
                                      float ax, float ay, float az,
                                      float mx, float my, float mz);

csc_status_t att_madgwick_get_quaternion(att_madgwick_handle_t ahrs, att_madgwick_quaternion_t *q);
csc_status_t att_madgwick_get_euler_rad(att_madgwick_handle_t ahrs, att_madgwick_euler_t *euler);
csc_status_t att_madgwick_get_euler_deg(att_madgwick_handle_t ahrs, att_madgwick_euler_t *euler);

#ifdef __cplusplus
}
#endif
