/**
 * @file filter_ema.h
 * @brief Production-ready, dimension-agnostic Exponential Moving Average (EMA) filter.
 * @defgroup dsp_filter_ema Exponential Moving Average Filter
 * @{
 *
 * Implements a recursive exponential moving average:
 *   S[k] = alpha * Y[k] + (1 - alpha) * S[k-1]
 *
 * ESP-IDF standard opaque handle architecture.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FILTER_EMA_BUFFER_SIZE(dim) ((dim) * 2)

/**
 * @brief Status return codes for filter_ema.
 */
typedef enum {
    FILTER_EMA_OK = 0,
    FILTER_EMA_ERR_INVALID_ARG = -1,
    FILTER_EMA_ERR_INVALID_STATE = -2,
    FILTER_EMA_ERR_NO_MEM = -3
} filter_ema_status_t;

/**
 * @brief Initialization mode for EMA filter.
 */
typedef enum {
    FILTER_EMA_INIT_ALPHA = 0,   /**< Explicit smoothing factor alpha */
    FILTER_EMA_INIT_WINDOW       /**< Window length N samples */
} filter_ema_init_mode_t;

/**
 * @brief Configuration structure for N-dimensional EMA filter.
 */
typedef struct {
    size_t dim;                           /**< Dimension count */
    filter_ema_init_mode_t mode;          /**< Configuration mode */

    /* Mode: FILTER_EMA_INIT_ALPHA */
    const float *alpha_array;             /**< Per-channel alpha in (0.0, 1.0] (array of size 'dim'). If NULL, uses scalar 'alpha' */
    float alpha;                          /**< Uniform scalar alpha fallback */

    /* Mode: FILTER_EMA_INIT_WINDOW */
    const uint32_t *window_samples_array; /**< Per-channel window length (array of size 'dim'). If NULL, uses scalar 'window_samples' */
    uint32_t window_samples;              /**< Uniform scalar window length fallback */

    float *memory_buffer;                 /**< Optional caller-allocated array of size FILTER_EMA_BUFFER_SIZE(dim). If NULL, allocated internally */
} filter_ema_config_t;

/**
 * @brief Opaque handle representing an initialized filter_ema instance.
 */
typedef struct filter_ema_t *filter_ema_handle_t;

/**
 * @brief Initialize the N-D EMA filter instance.
 *
 * @param[in]  config Pointer to configuration parameters.
 * @param[out] ret_filter Pointer to store returned filter handle.
 * @return filter_ema_status_t FILTER_EMA_OK on success, or error code.
 */
filter_ema_status_t filter_ema_init(const filter_ema_config_t *config, filter_ema_handle_t *ret_filter);

/**
 * @brief Deinitialize the filter and release resources.
 *
 * @param[in] filter Filter handle.
 * @return filter_ema_status_t FILTER_EMA_OK on success, or error code.
 */
filter_ema_status_t filter_ema_deinit(filter_ema_handle_t filter);

/**
 * @brief Reset all EMA accumulators to zero.
 *
 * @param[in] filter Initialized filter handle.
 * @return filter_ema_status_t FILTER_EMA_OK on success, or error code.
 */
filter_ema_status_t filter_ema_reset(filter_ema_handle_t filter);

/**
 * @brief Seed the EMA accumulators with an initial vector value.
 *
 * @param[in] filter Initialized filter handle.
 * @param[in] initial_values Array of size 'dim' with initial values.
 * @return filter_ema_status_t FILTER_EMA_OK on success, or error code.
 */
filter_ema_status_t filter_ema_set_state(filter_ema_handle_t filter, const float *initial_values);

/**
 * @brief Retrieve current EMA vector without updating.
 *
 * @param[in]  filter Initialized filter handle.
 * @param[out] out_averages Array of size 'dim' to store output values.
 * @return filter_ema_status_t FILTER_EMA_OK on success, or error code.
 */
filter_ema_status_t filter_ema_get_average(filter_ema_handle_t filter, float *out_averages);

/**
 * @brief Process an N-dimensional sample vector through the EMA filter.
 *
 * @param[in]  filter Initialized filter handle.
 * @param[in]  samples Array of size 'dim' with input samples.
 * @param[out] out_averages Array of size 'dim' for filtered outputs (nullable).
 * @return filter_ema_status_t FILTER_EMA_OK on success, or error code.
 */
filter_ema_status_t filter_ema_process(filter_ema_handle_t filter, const float *samples, float *out_averages);

/**
 * @brief Convenience function to process a 1D scalar sample (dim must be 1).
 *
 * @param[in]  filter Initialized 1D filter handle.
 * @param[in]  sample 1D input sample.
 * @param[out] out_average Pointer to store 1D filtered output.
 * @return filter_ema_status_t FILTER_EMA_OK on success, or error code.
 */
filter_ema_status_t filter_ema_process_scalar(filter_ema_handle_t filter, float sample, float *out_average);

#ifdef __cplusplus
}
#endif

/** @} */
