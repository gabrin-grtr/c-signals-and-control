/**
 * @file att_madgwick.h
 * @brief Production-ready, framework-agnostic Madgwick AHRS (Attitude and Heading Reference System).
 * @defgroup estimation_madgwick Madgwick AHRS
 * @{
 *
 * Implements the Madgwick gradient-descent attitude estimation algorithm for
 * 6-DOF (IMU: Accel + Gyro) and 9-DOF (MARG: Accel + Gyro + Mag) sensor streams.
 *
 * Fully framework-agnostic (Pure C99 standard library).
 * Outputs orientation in both unit Quaternions and Euler angles (Roll, Pitch, Yaw).
 * Includes geometric body-frame axis remapping to align physical PCB coordinates
 * with standard autonomous vehicle frames (e.g., FLU or NED).
 *
 * Units:
 *   - Gyroscope: [rad/s]
 *   - Accelerometer: [m/s^2] or normalized [g]
 *   - Magnetometer: [uT] or normalized
 *   - Euler angles: [rad] and [deg]
 *   - ESP-IDF standard opaque handle architecture.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Status return codes for att_madgwick.
 */
typedef enum {
    ATT_MADGWICK_OK = 0,
    ATT_MADGWICK_ERR_INVALID_ARG = -1,
    ATT_MADGWICK_ERR_INVALID_STATE = -2,
    ATT_MADGWICK_ERR_NO_MEM = -3
} att_madgwick_status_t;

/**
 * @brief Sensor axis identifier for remapping.
 */
typedef enum {
    ATT_MADGWICK_AXIS_X = 0,
    ATT_MADGWICK_AXIS_Y = 1,
    ATT_MADGWICK_AXIS_Z = 2
} att_madgwick_axis_t;

/**
 * @brief Remapping specification for a single body axis.
 */
typedef struct {
    att_madgwick_axis_t source_axis; /**< Source sensor axis (0=X, 1=Y, 2=Z) */
    int8_t sign;                     /**< Sign inversion (+1 or -1) */
} att_madgwick_axis_rule_t;

/**
 * @brief Complete 3-axis geometric remapping matrix.
 */
typedef struct {
    att_madgwick_axis_rule_t x_axis; /**< Mapping to vehicle Body X (Forward) */
    att_madgwick_axis_rule_t y_axis; /**< Mapping to vehicle Body Y (Left / East) */
    att_madgwick_axis_rule_t z_axis; /**< Mapping to vehicle Body Z (Up / Down) */
} att_madgwick_axis_remap_t;

/**
 * @brief Normalized unit quaternion structure.
 */
typedef struct {
    float q0; /**< Scalar component w */
    float q1; /**< Vector component x */
    float q2; /**< Vector component y */
    float q3; /**< Vector component z */
} att_madgwick_quaternion_t;

/**
 * @brief Euler angles representation.
 */
typedef struct {
    float roll;  /**< Roll angle around body X [rad or deg] */
    float pitch; /**< Pitch angle around body Y [rad or deg] */
    float yaw;   /**< Yaw angle around body Z [rad or deg] */
} att_madgwick_euler_t;

/**
 * @brief Configuration structure for Madgwick AHRS.
 */
typedef struct {
    float sample_period_s;             /**< Filter sampling period [s], must be > 0.0 */
    float beta;                        /**< Algorithm gain beta (typically 0.03 - 0.2), must be > 0.0 */
    att_madgwick_axis_remap_t remap;   /**< Geometric coordinate frame remapping */
} att_madgwick_config_t;

/**
 * @brief Opaque handle representing a Madgwick AHRS filter instance.
 */
typedef struct att_madgwick_t *att_madgwick_handle_t;

/**
 * @brief Initialize Madgwick AHRS.
 *
 * @param[in]  config Pointer to configuration parameters.
 * @param[out] ret_ahrs Pointer to store returned AHRS handle.
 * @return att_madgwick_status_t ATT_MADGWICK_OK on success, or error code.
 */
att_madgwick_status_t att_madgwick_init(const att_madgwick_config_t *config, att_madgwick_handle_t *ret_ahrs);

/**
 * @brief Deinitialize Madgwick AHRS and release resources.
 *
 * @param[in] ahrs Initialized AHRS handle.
 * @return att_madgwick_status_t ATT_MADGWICK_OK on success, or error code.
 */
att_madgwick_status_t att_madgwick_deinit(att_madgwick_handle_t ahrs);

/**
 * @brief Reset attitude quaternion to identity ([1, 0, 0, 0]^T).
 *
 * @param[in] ahrs Initialized AHRS handle.
 * @return att_madgwick_status_t ATT_MADGWICK_OK on success, or error code.
 */
att_madgwick_status_t att_madgwick_reset(att_madgwick_handle_t ahrs);

/**
 * @brief Apply geometric coordinate frame remapping to a 3D vector.
 *
 * @param[in]  remap Pointer to remapping rules.
 * @param[in]  in_vec Input 3-element vector [x, y, z].
 * @param[out] out_vec Remapped 3-element vector [x, y, z].
 * @return att_madgwick_status_t ATT_MADGWICK_OK on success, or error code.
 */
att_madgwick_status_t att_madgwick_remap_vector(const att_madgwick_axis_remap_t *remap,
                                                const float in_vec[3],
                                                float out_vec[3]);

/**
 * @brief Update attitude estimate using 6-DOF IMU data (Gyroscope + Accelerometer).
 *
 * @param[in] ahrs Initialized AHRS handle.
 * @param[in] gx Gyroscope X [rad/s].
 * @param[in] gy Gyroscope Y [rad/s].
 * @param[in] gz Gyroscope Z [rad/s].
 * @param[in] ax Accelerometer X [m/s^2 or g].
 * @param[in] ay Accelerometer Y [m/s^2 or g].
 * @param[in] az Accelerometer Z [m/s^2 or g].
 * @return att_madgwick_status_t ATT_MADGWICK_OK on success, or error code.
 */
att_madgwick_status_t att_madgwick_update_6dof(att_madgwick_handle_t ahrs,
                                               float gx, float gy, float gz,
                                               float ax, float ay, float az);

/**
 * @brief Update attitude estimate using 9-DOF MARG data (Gyroscope + Accelerometer + Magnetometer).
 *
 * @param[in] ahrs Initialized AHRS handle.
 * @param[in] gx Gyroscope X [rad/s].
 * @param[in] gy Gyroscope Y [rad/s].
 * @param[in] gz Gyroscope Z [rad/s].
 * @param[in] ax Accelerometer X [m/s^2 or g].
 * @param[in] ay Accelerometer Y [m/s^2 or g].
 * @param[in] az Accelerometer Z [m/s^2 or g].
 * @param[in] mx Magnetometer X [uT or normalized].
 * @param[in] my Magnetometer Y [uT or normalized].
 * @param[in] mz Magnetometer Z [uT or normalized].
 * @return att_madgwick_status_t ATT_MADGWICK_OK on success, or error code.
 */
att_madgwick_status_t att_madgwick_update_9dof(att_madgwick_handle_t ahrs,
                                               float gx, float gy, float gz,
                                               float ax, float ay, float az,
                                               float mx, float my, float mz);

/**
 * @brief Retrieve current attitude quaternion.
 *
 * @param[in]  ahrs Initialized AHRS handle.
 * @param[out] q Pointer to store quaternion.
 * @return att_madgwick_status_t ATT_MADGWICK_OK on success, or error code.
 */
att_madgwick_status_t att_madgwick_get_quaternion(att_madgwick_handle_t ahrs, att_madgwick_quaternion_t *q);

/**
 * @brief Retrieve current attitude as Euler angles in radians.
 *
 * @param[in]  ahrs Initialized AHRS handle.
 * @param[out] euler Pointer to store Euler angles [rad].
 * @return att_madgwick_status_t ATT_MADGWICK_OK on success, or error code.
 */
att_madgwick_status_t att_madgwick_get_euler_rad(att_madgwick_handle_t ahrs, att_madgwick_euler_t *euler);

/**
 * @brief Retrieve current attitude as Euler angles in degrees.
 *
 * @param[in]  ahrs Initialized AHRS handle.
 * @param[out] euler Pointer to store Euler angles [deg].
 * @return att_madgwick_status_t ATT_MADGWICK_OK on success, or error code.
 */
att_madgwick_status_t att_madgwick_get_euler_deg(att_madgwick_handle_t ahrs, att_madgwick_euler_t *euler);

#ifdef __cplusplus
}
#endif

/** @} */
