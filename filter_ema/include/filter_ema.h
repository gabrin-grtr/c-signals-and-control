/**
 * @file filter_ema.h
 * @brief N-dimensional exponential moving average (EMA) filter.
 *
 * Computes a running weighted average that reacts faster to recent samples
 * than to older ones, using a fixed memory footprint independent of window length.
 *
 * Difference equation per channel:
 *   S[k] = alpha * Y[k] + (1 - alpha) * S[k-1]
 *
 * Window-mode conversion:
 *   alpha = 2 / (N + 1), where N = window_samples >= 1
 *
 * Domains:
 *   - alpha: dimensionless in (0.0, 1.0] (1.0 = pass-through)
 *   - window_samples (N): integer sample count >= 1
 */

#pragma once

#include "csc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of csc_real_t elements required in config->memory_buffer. */
#define FILTER_EMA_BUFFER_SIZE(dim) ((dim) * 2u)
#define FILTER_EMA_STORAGE_BYTES    64u

#define FILTER_EMA_CONFIG_DEFAULT(dim_val, alpha_val, buf_ptr) \
    {                                                          \
        .dim = (dim_val),                                      \
        .mode = FILTER_EMA_INIT_ALPHA,                         \
        .alpha = (alpha_val),                                  \
        .memory_buffer = (buf_ptr)                             \
    }

#define FILTER_EMA_CONFIG_WINDOW(dim_val, window_n, buf_ptr) \
    {                                                        \
        .dim = (dim_val),                                    \
        .mode = FILTER_EMA_INIT_WINDOW,                      \
        .window_samples = (window_n),                        \
        .memory_buffer = (buf_ptr)                           \
    }

/* Backward-compatibility aliases for v0.1 callers. */
typedef csc_status_t filter_ema_status_t;
#define FILTER_EMA_OK                CSC_OK
#define FILTER_EMA_ERR_INVALID_ARG   CSC_ERR_INVALID_ARG
#define FILTER_EMA_ERR_INVALID_STATE CSC_ERR_INVALID_STATE
#define FILTER_EMA_ERR_NO_MEM        CSC_ERR_NO_MEM

/* Caller-owned opaque storage for static instantiation. */
typedef struct {
    union {
        void *align_ptr;
        csc_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[FILTER_EMA_STORAGE_BYTES];
} filter_ema_storage_t;

typedef enum {
    FILTER_EMA_INIT_ALPHA = 0,
    FILTER_EMA_INIT_WINDOW
} filter_ema_init_mode_t;

typedef struct {
    size_t dim;                           /**< Channel count (> 0) */
    filter_ema_init_mode_t mode;          /**< Initialization mode (default: ALPHA) */

    /* Alpha mode parameters */
    const csc_real_t *alpha_array;        /**< Per-channel alpha in (0, 1] (size dim, may be NULL) */
    csc_real_t alpha;                     /**< Scalar alpha in (0, 1] */

    /* Window mode parameters: alpha = 2 / (N + 1) */
    const uint32_t *window_samples_array; /**< Per-channel window length N >= 1 (size dim, may be NULL) */
    uint32_t window_samples;              /**< Scalar window length N >= 1 */

    /* Caller-allocated array of FILTER_EMA_BUFFER_SIZE(dim) elements.
     * Required for filter_ema_init(); may be NULL in filter_ema_create(). */
    csc_real_t *memory_buffer;
} filter_ema_config_t;

typedef struct filter_ema_t *filter_ema_handle_t;

csc_status_t filter_ema_init(filter_ema_storage_t *storage,
                             const filter_ema_config_t *config,
                             filter_ema_handle_t *ret_filter);

csc_status_t filter_ema_deinit(filter_ema_handle_t filter);

#if CSC_ENABLE_DYNAMIC_ALLOC
csc_status_t filter_ema_create(const filter_ema_config_t *config, filter_ema_handle_t *ret_filter);
csc_status_t filter_ema_destroy(filter_ema_handle_t filter);
#endif

csc_status_t filter_ema_reset(filter_ema_handle_t filter);
csc_status_t filter_ema_set_state(filter_ema_handle_t filter, const csc_real_t *initial_values);
csc_status_t filter_ema_get_average(filter_ema_handle_t filter, csc_real_t *out_averages);
csc_status_t filter_ema_get_fault_flags(filter_ema_handle_t filter, csc_fault_flags_t *out_flags);
csc_status_t filter_ema_clear_fault_flags(filter_ema_handle_t filter);

/**
 * @brief Filter an N-dimensional sample vector.
 *
 * @param[in]  filter       Filter handle.
 * @param[in]  samples      Input samples (size dim).
 * @param[out] out_averages Filtered outputs (size dim, may be NULL to update state only).
 */
csc_status_t filter_ema_process(filter_ema_handle_t filter, const csc_real_t *samples, csc_real_t *out_averages);

/**
 * @brief Single-channel variant of filter_ema_process() (requires dim == 1).
 */
csc_status_t filter_ema_process_scalar(filter_ema_handle_t filter, csc_real_t sample, csc_real_t *out_average);

#ifdef __cplusplus
}
#endif
