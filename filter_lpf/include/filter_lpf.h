/**
 * @file filter_lpf.h
 * @brief N-dimensional discrete first-order low-pass filter.
 *
 * Smooths noisy sensor signals by attenuating rapid high-frequency fluctuations
 * while preserving slower underlying trends.
 *
 * Difference equation per channel:
 *   y[k] = alpha * u[k] + (1 - alpha) * y[k-1]
 *
 * Cutoff-mode discretization (Backward Euler of H(s) = 1 / (tau*s + 1)):
 *   alpha = (2 * pi * fc * dt) / (1 + 2 * pi * fc * dt)
 *
 * Domains and units:
 *   - alpha: dimensionless in (0.0, 1.0] (1.0 = no filtering)
 *   - cutoff_freq_hz (fc): -3 dB frequency in [Hz] (> 0)
 *   - sample_period_s (dt): sampling period in [s] (> 0)
 */

#pragma once

#include "csc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of csc_real_t elements required in config->memory_buffer. */
#define FILTER_LPF_BUFFER_SIZE(dim) ((dim) * 2u)
#define FILTER_LPF_STORAGE_BYTES    64u

#define FILTER_LPF_CONFIG_DEFAULT(dim_val, alpha_val, buf_ptr) \
    {                                                          \
        .dim = (dim_val),                                      \
        .mode = FILTER_LPF_INIT_DIRECT,                        \
        .alpha = (alpha_val),                                  \
        .memory_buffer = (buf_ptr)                             \
    }

#define FILTER_LPF_CONFIG_CUTOFF(dim_val, fc_hz, dt_s, buf_ptr) \
    {                                                             \
        .dim = (dim_val),                                         \
        .mode = FILTER_LPF_INIT_CUTOFF,                           \
        .cutoff_freq_hz = (fc_hz),                                \
        .sample_period_s = (dt_s),                                \
        .memory_buffer = (buf_ptr)                                \
    }

/* Backward-compatibility aliases for v0.1 callers. */
typedef csc_status_t filter_lpf_status_t;
#define FILTER_LPF_OK                CSC_OK
#define FILTER_LPF_ERR_INVALID_ARG   CSC_ERR_INVALID_ARG
#define FILTER_LPF_ERR_INVALID_STATE CSC_ERR_INVALID_STATE
#define FILTER_LPF_ERR_NO_MEM        CSC_ERR_NO_MEM

/* Caller-owned opaque storage for static instantiation. */
typedef struct {
    union {
        void *align_ptr;
        csc_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[FILTER_LPF_STORAGE_BYTES];
} filter_lpf_storage_t;

typedef enum {
    FILTER_LPF_INIT_DIRECT = 0,
    FILTER_LPF_INIT_CUTOFF
} filter_lpf_init_mode_t;

typedef struct {
    size_t dim;                              /**< Channel count (> 0) */
    filter_lpf_init_mode_t mode;             /**< Initialization mode (default: DIRECT) */

    /* Direct mode parameters */
    const csc_real_t *alpha_array;           /**< Per-channel alpha in (0, 1] (size dim, may be NULL) */
    csc_real_t alpha;                        /**< Scalar alpha in (0, 1] */

    /* Cutoff mode parameters */
    const csc_real_t *cutoff_freq_hz_array;  /**< Per-channel -3 dB cutoff [Hz] (size dim, may be NULL) */
    csc_real_t cutoff_freq_hz;               /**< Scalar -3 dB cutoff [Hz] (> 0) */
    csc_real_t sample_period_s;              /**< Sampling period [s] (> 0) */

    /* Caller-allocated array of FILTER_LPF_BUFFER_SIZE(dim) elements.
     * Required for filter_lpf_init(); may be NULL in filter_lpf_create(). */
    csc_real_t *memory_buffer;
} filter_lpf_config_t;

typedef struct filter_lpf_t *filter_lpf_handle_t;

csc_status_t filter_lpf_init(filter_lpf_storage_t *storage,
                             const filter_lpf_config_t *config,
                             filter_lpf_handle_t *ret_filter);

csc_status_t filter_lpf_deinit(filter_lpf_handle_t filter);

#if CSC_ENABLE_DYNAMIC_ALLOC
csc_status_t filter_lpf_create(const filter_lpf_config_t *config, filter_lpf_handle_t *ret_filter);
csc_status_t filter_lpf_destroy(filter_lpf_handle_t filter);
#endif

csc_status_t filter_lpf_reset(filter_lpf_handle_t filter);
csc_status_t filter_lpf_set_state(filter_lpf_handle_t filter, const csc_real_t *initial_values);
csc_status_t filter_lpf_get_output(filter_lpf_handle_t filter, csc_real_t *out_values);
csc_status_t filter_lpf_get_fault_flags(filter_lpf_handle_t filter, csc_fault_flags_t *out_flags);
csc_status_t filter_lpf_clear_fault_flags(filter_lpf_handle_t filter);

/**
 * @brief Filter an N-dimensional input vector.
 *
 * @param[in]  filter       Filter handle.
 * @param[in]  input        Input samples (size dim).
 * @param[out] out_filtered Filtered outputs (size dim, may be NULL to update state only).
 */
csc_status_t filter_lpf_process(filter_lpf_handle_t filter, const csc_real_t *input, csc_real_t *out_filtered);

/**
 * @brief Single-channel variant of filter_lpf_process() (requires dim == 1).
 */
csc_status_t filter_lpf_process_scalar(filter_lpf_handle_t filter, csc_real_t input, csc_real_t *out_filtered);

#ifdef __cplusplus
}
#endif
