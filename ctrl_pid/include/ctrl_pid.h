/**
 * @file ctrl_pid.h
 * @brief Production-ready, dimension-agnostic Proportional-Integral-Derivative (PID) Controller.
 * @defgroup ctrl_pid PID Controller
 * @{
 *
 * Implements a robust, zero-heap-by-default N-dimensional PID controller with:
 *   - Static-first opaque storage initialization (optional dynamic create/destroy)
 *   - Anti-windup clamping (prevents integral accumulation during actuator saturation)
 *   - Derivative kick avoidance (computes derivative on process measurement, not error)
 *   - Optional direct velocity/derivative ingestion from state observers
 *   - Feedforward control signal injection
 *   - Output saturation boundaries [out_min, out_max] and optional slew-rate limiting
 *   - Non-finite input protection, safe-state fallback, and fault/telemetry getters
 */

#pragma once

#include "csc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CTRL_PID_BUFFER_SIZE(dim) ((dim) * 8u)
#define CTRL_PID_STORAGE_BYTES    128u

/* Transition aliases for v0.1 compatibility */
typedef csc_status_t ctrl_pid_status_t;
#define CTRL_PID_OK                CSC_OK
#define CTRL_PID_ERR_INVALID_ARG   CSC_ERR_INVALID_ARG
#define CTRL_PID_ERR_INVALID_STATE CSC_ERR_INVALID_STATE
#define CTRL_PID_ERR_NO_MEM        CSC_ERR_NO_MEM

/**
 * @brief Opaque caller-owned storage for static PID instantiation.
 */
typedef struct {
    union {
        void *align_ptr;
        csc_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[CTRL_PID_STORAGE_BYTES];
} ctrl_pid_storage_t;

/**
 * @brief Configuration structure for N-dimensional PID controller.
 */
typedef struct {
    size_t dim;                   /**< Dimension count (must be > 0) */
    csc_real_t sample_period_s;   /**< Loop sampling period [s], must be > 0.0 */

    /* Per-channel gains (array of size 'dim', or NULL to fallback to scalar) */
    const csc_real_t *kp_array;   /**< Per-channel proportional gain (nullable) */
    const csc_real_t *ki_array;   /**< Per-channel integral gain [1/s] (nullable) */
    const csc_real_t *kd_array;   /**< Per-channel derivative gain [s] (nullable) */
    csc_real_t kp;                /**< Uniform proportional gain fallback */
    csc_real_t ki;                /**< Uniform integral gain fallback */
    csc_real_t kd;                /**< Uniform derivative gain fallback */

    /* Per-channel output saturation limits (array of size 'dim', or NULL to fallback) */
    const csc_real_t *out_min_array; /**< Per-channel minimum output saturation limit (nullable) */
    const csc_real_t *out_max_array; /**< Per-channel maximum output saturation limit (nullable) */
    csc_real_t out_min;              /**< Uniform minimum output saturation limit fallback */
    csc_real_t out_max;              /**< Uniform maximum output saturation limit fallback */

    /* Safety parameters */
    csc_real_t max_rate_per_s;    /**< Optional output slew-rate limit [units/s] (<= 0 disables) */
    csc_real_t safe_output;       /**< Output value emitted during safe state or non-finite fault */

    /**
     * @brief Caller-allocated array of size CTRL_PID_BUFFER_SIZE(dim).
     *
     * Required for ctrl_pid_init() (static-first, zero-heap).
     * Optional (may be NULL) only when using ctrl_pid_create().
     */
    csc_real_t *memory_buffer;
} ctrl_pid_config_t;

/**
 * @brief Opaque handle representing an N-dimensional PID controller instance.
 */
typedef struct ctrl_pid_t *ctrl_pid_handle_t;

/**
 * @brief Initialize an N-D PID controller using caller-owned static storage (zero heap).
 *
 * @param[out] storage Caller-owned storage struct.
 * @param[in]  config  Pointer to configuration parameters (memory_buffer must be non-NULL).
 * @param[out] ret_pid Pointer to store returned controller handle.
 * @return csc_status_t CSC_OK on success, or error code.
 */
csc_status_t ctrl_pid_init(ctrl_pid_storage_t *storage,
                           const ctrl_pid_config_t *config,
                           ctrl_pid_handle_t *ret_pid);

/**
 * @brief Deinitialize a statically initialized PID controller.
 *
 * @param[in] pid Initialized PID controller handle.
 * @return csc_status_t CSC_OK on success, or error code.
 */
csc_status_t ctrl_pid_deinit(ctrl_pid_handle_t pid);

#if CSC_ENABLE_DYNAMIC_ALLOC
/**
 * @brief Allocate and initialize an N-D PID controller on the heap (optional API).
 *
 * @param[in]  config  Pointer to configuration parameters.
 * @param[out] ret_pid Pointer to store returned controller handle.
 * @return csc_status_t CSC_OK on success, or error code.
 */
csc_status_t ctrl_pid_create(const ctrl_pid_config_t *config, ctrl_pid_handle_t *ret_pid);

/**
 * @brief Deinitialize and free a heap-allocated PID controller.
 *
 * @param[in] pid Handle created by ctrl_pid_create().
 * @return csc_status_t CSC_OK on success, or error code.
 */
csc_status_t ctrl_pid_destroy(ctrl_pid_handle_t pid);
#endif

/**
 * @brief Reset PID integral accumulators, historical states, and active faults.
 */
csc_status_t ctrl_pid_reset(ctrl_pid_handle_t pid);

/* --- Runtime Setters --- */

csc_status_t ctrl_pid_set_gains(ctrl_pid_handle_t pid, csc_real_t kp, csc_real_t ki, csc_real_t kd);
csc_status_t ctrl_pid_set_gains_channel(ctrl_pid_handle_t pid, size_t channel, csc_real_t kp, csc_real_t ki, csc_real_t kd);
csc_status_t ctrl_pid_set_limits(ctrl_pid_handle_t pid, csc_real_t out_min, csc_real_t out_max);
csc_status_t ctrl_pid_set_limits_channel(ctrl_pid_handle_t pid, size_t channel, csc_real_t out_min, csc_real_t out_max);
csc_status_t ctrl_pid_set_rate_limit(ctrl_pid_handle_t pid, csc_real_t max_rate_per_s);
csc_status_t ctrl_pid_set_safe_output(ctrl_pid_handle_t pid, csc_real_t safe_output);

/* --- Safety Controls --- */

csc_status_t ctrl_pid_enter_safe_state(ctrl_pid_handle_t pid);
csc_status_t ctrl_pid_clear_safe_state(ctrl_pid_handle_t pid);
csc_status_t ctrl_pid_clear_fault_flags(ctrl_pid_handle_t pid);

/* --- Monitoring & Telemetry Getters --- */

csc_status_t ctrl_pid_get_fault_flags(ctrl_pid_handle_t pid, csc_fault_flags_t *out_flags);
csc_status_t ctrl_pid_get_last_output(ctrl_pid_handle_t pid, size_t channel, csc_real_t *out_value);
csc_status_t ctrl_pid_get_integral(ctrl_pid_handle_t pid, size_t channel, csc_real_t *out_value);
csc_status_t ctrl_pid_is_saturated(ctrl_pid_handle_t pid, size_t channel, bool *out_saturated);

/* --- Execution --- */

csc_status_t ctrl_pid_process(ctrl_pid_handle_t pid,
                              const csc_real_t *setpoints,
                              const csc_real_t *measurements,
                              const csc_real_t *feedforwards,
                              const csc_real_t *observer_derivatives,
                              csc_real_t *out_control_signals);

csc_status_t ctrl_pid_process_scalar(ctrl_pid_handle_t pid,
                                     csc_real_t setpoint,
                                     csc_real_t measurement,
                                     csc_real_t feedforward,
                                     const csc_real_t *observer_derivative,
                                     csc_real_t *out_control_signal);

#ifdef __cplusplus
}
#endif

/** @} */
