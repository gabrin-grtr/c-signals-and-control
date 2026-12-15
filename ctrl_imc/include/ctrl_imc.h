/**
 * @file ctrl_imc.h
 * @brief N-dimensional first-order Internal Model Control (IMC) controller.
 *
 * Regulates first-order physical plants (such as thermal chambers, DC motor
 * velocity loops, or fluid levels) using plant parameters rather than manual
 * PID gain tuning.
 *
 * Continuous model and tuning filter:
 *   Plant:  Gp(s) = kp / (tau_p * s + 1)
 *   Filter: F(s)  = 1 / (tau_c * s + 1)
 *
 * Tustin-discretized control law per channel (dt = sample_period_s):
 *   e[k] = r[k] - y[k]
 *   u[k] = u[k-1] + k1 * e[k] + k2 * e[k-1]
 *   k1   = dt / (2 * tau_c * kp) + tau_p / (tau_c * kp)
 *   k2   = dt / (2 * tau_c * kp) - tau_p / (tau_c * kp)
 *
 * Units:
 *   - r, y: measurement unit [y]
 *   - u, out_min, out_max, safe_output: actuator unit [u]
 *   - kp (plant_gain): [y/u] (!= 0), tau_p, tau_c, dt: [s] (> 0)
 */

#pragma once

#include "csc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of csc_real_t elements required in config->memory_buffer. */
#define CTRL_IMC_BUFFER_SIZE(dim) ((dim) * 6u)
#define CTRL_IMC_STORAGE_BYTES    128u

/* Minimal quick-start initializer; leaves output saturation and rate limiting disabled. */
#define CTRL_IMC_CONFIG_DEFAULT(dim_val, dt_s, kp_val, tau_p_s, tau_c_s, buf_ptr) \
    {                                                                             \
        .dim = (dim_val),                                                         \
        .sample_period_s = (dt_s),                                                \
        .plant_gain = (kp_val),                                                   \
        .plant_time_constant_s = (tau_p_s),                                       \
        .control_time_constant_s = (tau_c_s),                                     \
        .memory_buffer = (buf_ptr)                                                \
    }

/* Backward-compatibility aliases for v0.1 callers. */
typedef csc_status_t ctrl_imc_status_t;
#define CTRL_IMC_OK                CSC_OK
#define CTRL_IMC_ERR_INVALID_ARG   CSC_ERR_INVALID_ARG
#define CTRL_IMC_ERR_INVALID_STATE CSC_ERR_INVALID_STATE
#define CTRL_IMC_ERR_NO_MEM        CSC_ERR_NO_MEM

/* Caller-owned opaque storage for static instantiation. */
typedef struct {
    union {
        void *align_ptr;
        csc_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[CTRL_IMC_STORAGE_BYTES];
} ctrl_imc_storage_t;

typedef struct {
    size_t dim;                                       /**< Channel count (> 0) */
    csc_real_t sample_period_s;                       /**< Sampling period in seconds (> 0) */

    /* Per-channel plant parameters (optional; NULL uses scalar values) */
    const csc_real_t *plant_gain_array;               /**< Plant static gains [y/u] (size dim, may be NULL) */
    const csc_real_t *plant_time_constant_s_array;    /**< Plant time constants [s] (size dim, may be NULL) */
    const csc_real_t *control_time_constant_s_array;  /**< Closed-loop time constants [s] (size dim, may be NULL) */
    csc_real_t plant_gain;                            /**< Scalar plant static gain [y/u] (!= 0) */
    csc_real_t plant_time_constant_s;                 /**< Scalar plant time constant [s] (> 0) */
    csc_real_t control_time_constant_s;               /**< Scalar closed-loop time constant [s] (> 0) */

    /* Output limits (optional; NULL uses scalar values).
     * When both out_min and out_max are 0, saturation is disabled [-CSC_REAL_MAX, +CSC_REAL_MAX]. */
    const csc_real_t *out_min_array;                  /**< Lower limits (size dim, may be NULL) */
    const csc_real_t *out_max_array;                  /**< Upper limits (size dim, may be NULL) */
    csc_real_t out_min;                               /**< Scalar lower limit */
    csc_real_t out_max;                               /**< Scalar upper limit (> out_min, or both 0 for unbounded) */

    csc_real_t max_rate_per_s;                        /**< Slew-rate limit [units/s]; <= 0 disables */
    csc_real_t safe_output;                           /**< Output emitted in safe state or on non-finite input */

    /* Caller-allocated array of CTRL_IMC_BUFFER_SIZE(dim) elements.
     * Required for ctrl_imc_init(); may be NULL in ctrl_imc_create(). */
    csc_real_t *memory_buffer;
} ctrl_imc_config_t;

typedef struct ctrl_imc_t *ctrl_imc_handle_t;

/**
 * @brief Initialize an IMC instance using caller-owned storage.
 */
csc_status_t ctrl_imc_init(ctrl_imc_storage_t *storage,
                           const ctrl_imc_config_t *config,
                           ctrl_imc_handle_t *ret_imc);

csc_status_t ctrl_imc_deinit(ctrl_imc_handle_t imc);

#if CSC_ENABLE_DYNAMIC_ALLOC
/**
 * @brief Allocate and initialize an IMC instance on the heap.
 */
csc_status_t ctrl_imc_create(const ctrl_imc_config_t *config, ctrl_imc_handle_t *ret_imc);
csc_status_t ctrl_imc_destroy(ctrl_imc_handle_t imc);
#endif

/**
 * @brief Zero historical states and fault flags.
 */
csc_status_t ctrl_imc_reset(ctrl_imc_handle_t imc);

csc_status_t ctrl_imc_set_limits(ctrl_imc_handle_t imc, csc_real_t out_min, csc_real_t out_max);
csc_status_t ctrl_imc_set_rate_limit(ctrl_imc_handle_t imc, csc_real_t max_rate_per_s);
csc_status_t ctrl_imc_set_safe_output(ctrl_imc_handle_t imc, csc_real_t safe_output);

/**
 * @brief Latch safe state, zero history, and emit safe_output until cleared.
 */
csc_status_t ctrl_imc_enter_safe_state(ctrl_imc_handle_t imc);
csc_status_t ctrl_imc_clear_safe_state(ctrl_imc_handle_t imc);
csc_status_t ctrl_imc_clear_fault_flags(ctrl_imc_handle_t imc);

csc_status_t ctrl_imc_get_fault_flags(ctrl_imc_handle_t imc, csc_fault_flags_t *out_flags);
csc_status_t ctrl_imc_get_last_output(ctrl_imc_handle_t imc, size_t channel, csc_real_t *out_value);
csc_status_t ctrl_imc_is_saturated(ctrl_imc_handle_t imc, size_t channel, bool *out_saturated);

/**
 * @brief Compute N-dimensional IMC control outputs for one sample.
 *
 * @param[in]  imc                 Controller handle.
 * @param[in]  references          Target setpoints (size dim).
 * @param[in]  measurements        Current process measurements (size dim).
 * @param[out] out_control_signals Computed control outputs (size dim).
 */
csc_status_t ctrl_imc_process(ctrl_imc_handle_t imc,
                              const csc_real_t *references,
                              const csc_real_t *measurements,
                              csc_real_t *out_control_signals);

/**
 * @brief Single-channel variant of ctrl_imc_process() (requires dim == 1).
 */
csc_status_t ctrl_imc_process_scalar(ctrl_imc_handle_t imc,
                                     csc_real_t reference,
                                     csc_real_t measurement,
                                     csc_real_t *out_control_signal);

#ifdef __cplusplus
}
#endif
