/**
 * @file ctrl_pid.h
 * @brief N-dimensional parallel PID controller.
 *
 * Drives one or more measured variables (such as motor speed, position, or
 * temperature) toward target setpoints by combining proportional, integral,
 * and derivative feedback.
 *
 * Discrete control law per channel at sample k (dt = sample_period_s):
 *   e[k] = r[k] - y[k]
 *   P[k] = kp * e[k]
 *   D[k] = -kd * (y[k] - y[k-1]) / dt   (or -kd * observer_derivative[k])
 *   u[k] = clamp(P[k] + I[k-1] + D[k] + ff[k], out_min, out_max)
 *   I[k] = I[k-1] + ki * e[k] * dt      (paused when saturated in error direction)
 *
 * Units:
 *   - r, y: measurement unit [y]
 *   - u, ff, out_min, out_max, safe_output: actuator unit [u]
 *   - dt: seconds [s], kp: [u/y], ki: [u/(y*s)], kd: [u*s/y], max_rate_per_s: [u/s]
 */

#pragma once

#include "csc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of csc_real_t elements required in config->memory_buffer. */
#define CTRL_PID_BUFFER_SIZE(dim) ((dim) * 8u)
#define CTRL_PID_STORAGE_BYTES    128u

/* Minimal quick-start initializer; leaves output saturation and rate limiting disabled. */
#define CTRL_PID_CONFIG_DEFAULT(dim_val, dt_s, kp_val, ki_val, kd_val, buf_ptr) \
    {                                                                           \
        .dim = (dim_val),                                                       \
        .sample_period_s = (dt_s),                                              \
        .kp = (kp_val),                                                         \
        .ki = (ki_val),                                                         \
        .kd = (kd_val),                                                         \
        .memory_buffer = (buf_ptr)                                              \
    }

/* Backward-compatibility aliases for v0.1 callers. */
typedef csc_status_t ctrl_pid_status_t;
#define CTRL_PID_OK                CSC_OK
#define CTRL_PID_ERR_INVALID_ARG   CSC_ERR_INVALID_ARG
#define CTRL_PID_ERR_INVALID_STATE CSC_ERR_INVALID_STATE
#define CTRL_PID_ERR_NO_MEM        CSC_ERR_NO_MEM

/* Caller-owned opaque storage for static instantiation. */
typedef struct {
    union {
        void *align_ptr;
        csc_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[CTRL_PID_STORAGE_BYTES];
} ctrl_pid_storage_t;

typedef struct {
    size_t dim;                      /**< Channel count (> 0) */
    csc_real_t sample_period_s;      /**< Sampling period in seconds (> 0) */

    /* Per-channel gains (optional; NULL uses the corresponding scalar value) */
    const csc_real_t *kp_array;      /**< Proportional gains (size dim, may be NULL) */
    const csc_real_t *ki_array;      /**< Integral gains [1/s] (size dim, may be NULL) */
    const csc_real_t *kd_array;      /**< Derivative gains [s] (size dim, may be NULL) */
    csc_real_t kp;                   /**< Scalar proportional gain */
    csc_real_t ki;                   /**< Scalar integral gain [1/s] */
    csc_real_t kd;                   /**< Scalar derivative gain [s] */

    /* Output limits (optional; NULL uses scalar values).
     * When both out_min and out_max are 0, saturation is disabled [-CSC_REAL_MAX, +CSC_REAL_MAX]. */
    const csc_real_t *out_min_array; /**< Lower limits (size dim, may be NULL) */
    const csc_real_t *out_max_array; /**< Upper limits (size dim, may be NULL) */
    csc_real_t out_min;              /**< Scalar lower limit */
    csc_real_t out_max;              /**< Scalar upper limit (> out_min, or both 0 for unbounded) */

    csc_real_t max_rate_per_s;       /**< Slew-rate limit [units/s]; <= 0 disables */
    csc_real_t safe_output;          /**< Output emitted in safe state or on non-finite input */

    /* Caller-allocated array of CTRL_PID_BUFFER_SIZE(dim) elements.
     * Required for ctrl_pid_init(); may be NULL in ctrl_pid_create(). */
    csc_real_t *memory_buffer;
} ctrl_pid_config_t;

typedef struct ctrl_pid_t *ctrl_pid_handle_t;

/**
 * @brief Initialize a PID instance using caller-owned storage.
 */
csc_status_t ctrl_pid_init(ctrl_pid_storage_t *storage,
                           const ctrl_pid_config_t *config,
                           ctrl_pid_handle_t *ret_pid);

csc_status_t ctrl_pid_deinit(ctrl_pid_handle_t pid);

#if CSC_ENABLE_DYNAMIC_ALLOC
/**
 * @brief Allocate and initialize a PID instance on the heap.
 */
csc_status_t ctrl_pid_create(const ctrl_pid_config_t *config, ctrl_pid_handle_t *ret_pid);
csc_status_t ctrl_pid_destroy(ctrl_pid_handle_t pid);
#endif

/**
 * @brief Zero integral accumulators, history, and fault flags.
 */
csc_status_t ctrl_pid_reset(ctrl_pid_handle_t pid);

csc_status_t ctrl_pid_set_gains(ctrl_pid_handle_t pid, csc_real_t kp, csc_real_t ki, csc_real_t kd);
csc_status_t ctrl_pid_set_gains_channel(ctrl_pid_handle_t pid, size_t channel, csc_real_t kp, csc_real_t ki, csc_real_t kd);
csc_status_t ctrl_pid_set_limits(ctrl_pid_handle_t pid, csc_real_t out_min, csc_real_t out_max);
csc_status_t ctrl_pid_set_limits_channel(ctrl_pid_handle_t pid, size_t channel, csc_real_t out_min, csc_real_t out_max);
csc_status_t ctrl_pid_set_rate_limit(ctrl_pid_handle_t pid, csc_real_t max_rate_per_s);
csc_status_t ctrl_pid_set_safe_output(ctrl_pid_handle_t pid, csc_real_t safe_output);

/**
 * @brief Latch safe state, zero integral terms, and emit safe_output until cleared.
 */
csc_status_t ctrl_pid_enter_safe_state(ctrl_pid_handle_t pid);
csc_status_t ctrl_pid_clear_safe_state(ctrl_pid_handle_t pid);
csc_status_t ctrl_pid_clear_fault_flags(ctrl_pid_handle_t pid);

csc_status_t ctrl_pid_get_fault_flags(ctrl_pid_handle_t pid, csc_fault_flags_t *out_flags);
csc_status_t ctrl_pid_get_last_output(ctrl_pid_handle_t pid, size_t channel, csc_real_t *out_value);
csc_status_t ctrl_pid_get_integral(ctrl_pid_handle_t pid, size_t channel, csc_real_t *out_value);
csc_status_t ctrl_pid_is_saturated(ctrl_pid_handle_t pid, size_t channel, bool *out_saturated);

/**
 * @brief Compute N-dimensional PID control outputs for one sample.
 *
 * @param[in]  pid                  Controller handle.
 * @param[in]  setpoints            Target references (size dim).
 * @param[in]  measurements         Current process measurements (size dim).
 * @param[in]  feedforwards         Optional feedforward terms (size dim, may be NULL).
 * @param[in]  observer_derivatives Optional external dy/dt values (size dim, may be NULL).
 * @param[out] out_control_signals  Computed control outputs (size dim).
 */
csc_status_t ctrl_pid_process(ctrl_pid_handle_t pid,
                              const csc_real_t *setpoints,
                              const csc_real_t *measurements,
                              const csc_real_t *feedforwards,
                              const csc_real_t *observer_derivatives,
                              csc_real_t *out_control_signals);

/**
 * @brief Single-channel variant of ctrl_pid_process() (requires dim == 1).
 */
csc_status_t ctrl_pid_process_scalar(ctrl_pid_handle_t pid,
                                     csc_real_t setpoint,
                                     csc_real_t measurement,
                                     csc_real_t feedforward,
                                     const csc_real_t *observer_derivative,
                                     csc_real_t *out_control_signal);

#ifdef __cplusplus
}
#endif
