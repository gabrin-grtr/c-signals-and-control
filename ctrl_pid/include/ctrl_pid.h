/**
 * @file ctrl_pid.h
 * @brief Production-ready, dimension-agnostic Proportional-Integral-Derivative (PID) Controller.
 * @defgroup ctrl_pid PID Controller
 * @{
 *
 * Implements a robust N-dimensional PID controller with:
 *   - Anti-windup clamping (prevents integral accumulation during actuator saturation)
 *   - Derivative kick avoidance (computes derivative on process measurement, not error)
 *   - Optional direct velocity/derivative ingestion from state observers
 *   - Feedforward control signal injection
 *   - Strict output saturation boundaries [out_min, out_max]
 *   - ESP-IDF standard opaque handle architecture.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CTRL_PID_BUFFER_SIZE(dim) ((dim) * 8)

/**
 * @brief Status return codes for ctrl_pid.
 */
typedef enum {
    CTRL_PID_OK = 0,
    CTRL_PID_ERR_INVALID_ARG = -1,
    CTRL_PID_ERR_INVALID_STATE = -2,
    CTRL_PID_ERR_NO_MEM = -3
} ctrl_pid_status_t;

/**
 * @brief Configuration structure for N-dimensional PID controller.
 */
typedef struct {
    size_t dim;                   /**< Dimension count */
    float sample_period_s;        /**< Loop sampling period [s], must be > 0.0 */

    /* Per-channel gains (array of size 'dim', or NULL to fallback to scalar) */
    const float *kp_array;        /**< Per-channel proportional gain (nullable) */
    const float *ki_array;        /**< Per-channel integral gain [1/s] (nullable) */
    const float *kd_array;        /**< Per-channel derivative gain [s] (nullable) */
    float kp;                     /**< Uniform proportional gain fallback */
    float ki;                     /**< Uniform integral gain fallback */
    float kd;                     /**< Uniform derivative gain fallback */

    /* Per-channel output saturation limits (array of size 'dim', or NULL to fallback) */
    const float *out_min_array;   /**< Per-channel minimum output saturation limit (nullable) */
    const float *out_max_array;   /**< Per-channel maximum output saturation limit (nullable) */
    float out_min;                /**< Uniform minimum output saturation limit fallback */
    float out_max;                /**< Uniform maximum output saturation limit fallback */

    float *memory_buffer;         /**< Optional caller-allocated array of size CTRL_PID_BUFFER_SIZE(dim). If NULL, allocated dynamically. */
} ctrl_pid_config_t;

/**
 * @brief Opaque handle representing an N-dimensional PID controller instance.
 */
typedef struct ctrl_pid_t *ctrl_pid_handle_t;

/**
 * @brief Initialize the N-D PID controller.
 *
 * @param[in]  config Pointer to configuration parameters.
 * @param[out] ret_pid Pointer to store returned controller handle.
 * @return ctrl_pid_status_t CTRL_PID_OK on success, or error code.
 */
ctrl_pid_status_t ctrl_pid_init(const ctrl_pid_config_t *config, ctrl_pid_handle_t *ret_pid);

/**
 * @brief Deinitialize PID controller and release resources.
 *
 * @param[in] pid Initialized PID controller handle.
 * @return ctrl_pid_status_t CTRL_PID_OK on success, or error code.
 */
ctrl_pid_status_t ctrl_pid_deinit(ctrl_pid_handle_t pid);

/**
 * @brief Reset PID integral accumulators and historical states to zero.
 *
 * @param[in] pid Initialized PID controller handle.
 * @return ctrl_pid_status_t CTRL_PID_OK on success, or error code.
 */
ctrl_pid_status_t ctrl_pid_reset(ctrl_pid_handle_t pid);

/**
 * @brief Update PID gains uniformly across all channels dynamically at runtime.
 *
 * @param[in] pid Initialized PID controller handle.
 * @param[in] kp Proportional gain.
 * @param[in] ki Integral gain.
 * @param[in] kd Derivative gain.
 * @return ctrl_pid_status_t CTRL_PID_OK on success, or error code.
 */
ctrl_pid_status_t ctrl_pid_set_gains(ctrl_pid_handle_t pid, float kp, float ki, float kd);

/**
 * @brief Update PID gains for a specific channel dynamically at runtime.
 *
 * @param[in] pid Initialized PID controller handle.
 * @param[in] channel Channel index [0 .. dim-1].
 * @param[in] kp Proportional gain.
 * @param[in] ki Integral gain.
 * @param[in] kd Derivative gain.
 * @return ctrl_pid_status_t CTRL_PID_OK on success, or error code.
 */
ctrl_pid_status_t ctrl_pid_set_gains_channel(ctrl_pid_handle_t pid, size_t channel, float kp, float ki, float kd);

/**
 * @brief Update output saturation limits uniformly across all channels dynamically at runtime.
 *
 * @param[in] pid Initialized PID controller handle.
 * @param[in] out_min Lower saturation limit.
 * @param[in] out_max Upper saturation limit (must be > out_min).
 * @return ctrl_pid_status_t CTRL_PID_OK on success, or error code.
 */
ctrl_pid_status_t ctrl_pid_set_limits(ctrl_pid_handle_t pid, float out_min, float out_max);

/**
 * @brief Update output saturation limits for a specific channel dynamically at runtime.
 *
 * @param[in] pid Initialized PID controller handle.
 * @param[in] channel Channel index [0 .. dim-1].
 * @param[in] out_min Lower saturation limit.
 * @param[in] out_max Upper saturation limit (must be > out_min).
 * @return ctrl_pid_status_t CTRL_PID_OK on success, or error code.
 */
ctrl_pid_status_t ctrl_pid_set_limits_channel(ctrl_pid_handle_t pid, size_t channel, float out_min, float out_max);

/**
 * @brief Compute N-dimensional PID control actions.
 *
 * @param[in]  pid Initialized PID controller handle.
 * @param[in]  setpoints Target reference values (array of size 'dim').
 * @param[in]  measurements Current feedback measurements (array of size 'dim').
 * @param[in]  feedforwards Direct feedforward contributions (array of size 'dim', or NULL for 0.0).
 * @param[in]  observer_derivatives Optional external derivatives (array of size 'dim', or NULL).
 * @param[out] out_control_signals Computed saturated control outputs (array of size 'dim').
 * @return ctrl_pid_status_t CTRL_PID_OK on success, or error code.
 */
ctrl_pid_status_t ctrl_pid_process(ctrl_pid_handle_t pid,
                                   const float *setpoints,
                                   const float *measurements,
                                   const float *feedforwards,
                                   const float *observer_derivatives,
                                   float *out_control_signals);

/**
 * @brief Convenience function to process a 1D scalar PID loop (dim must be 1).
 *
 * @param[in]  pid Initialized 1D PID controller handle.
 * @param[in]  setpoint Target reference value.
 * @param[in]  measurement Current feedback measurement.
 * @param[in]  feedforward Direct feedforward contribution.
 * @param[in]  observer_derivative Optional external derivative (nullable).
 * @param[out] out_control_signal Computed control output.
 * @return ctrl_pid_status_t CTRL_PID_OK on success, or error code.
 */
ctrl_pid_status_t ctrl_pid_process_scalar(ctrl_pid_handle_t pid,
                                          float setpoint,
                                          float measurement,
                                          float feedforward,
                                          const float *observer_derivative,
                                          float *out_control_signal);

#ifdef __cplusplus
}
#endif

/** @} */
