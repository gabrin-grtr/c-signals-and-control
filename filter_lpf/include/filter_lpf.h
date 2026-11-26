/**
 * @file filter_lpf.h
 * @brief Production-ready, dimension-agnostic First-Order Low-Pass Filter (LPF).
 * @defgroup dsp_filter_lpf First-Order Low-Pass Filter
 * @{
 *
 * Implements an N-dimensional discrete first-order IIR low-pass filter:
 *   y[k][i] = alpha[i] * u[k][i] + (1 - alpha[i]) * y[k-1][i]
 *
 * Both states AND parameters (alpha / cutoff frequency) are fully multidimensional,
 * allowing each channel to have distinct cutoff dynamics.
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

#define FILTER_LPF_BUFFER_SIZE(dim) ((dim) * 2)

/**
 * @brief Status return codes for filter_lpf.
 */
typedef enum {
    FILTER_LPF_OK = 0,
    FILTER_LPF_ERR_INVALID_ARG = -1,
    FILTER_LPF_ERR_INVALID_STATE = -2,
    FILTER_LPF_ERR_NO_MEM = -3
} filter_lpf_status_t;

/**
 * @brief Initialization mode for the low-pass filter.
 */
typedef enum {
    FILTER_LPF_INIT_DIRECT = 0,   /**< Explicit smoothing factor alpha */
    FILTER_LPF_INIT_CUTOFF        /**< Cutoff frequency [Hz] and sample period [s] */
} filter_lpf_init_mode_t;

/**
 * @brief Configuration structure for N-dimensional low-pass filter.
 */
typedef struct {
    size_t dim;                           /**< Dimension count */
    filter_lpf_init_mode_t mode;          /**< Configuration mode */

    /* Mode: FILTER_LPF_INIT_DIRECT */
    const float *alpha_array;             /**< Per-channel alpha in (0.0, 1.0] (array of size 'dim'). If NULL, uses scalar 'alpha' */
    float alpha;                          /**< Uniform scalar alpha fallback */

    /* Mode: FILTER_LPF_INIT_CUTOFF */
    const float *cutoff_freq_hz_array;    /**< Per-channel -3dB cutoff frequency [Hz] (size 'dim'). If NULL, uses scalar 'cutoff_freq_hz' */
    float cutoff_freq_hz;                 /**< Uniform scalar cutoff frequency fallback */
    float sample_period_s;                /**< Sampling period [s], must be > 0.0 */

    float *memory_buffer;                 /**< Optional caller-allocated array of size FILTER_LPF_BUFFER_SIZE(dim). If NULL, allocated internally */
} filter_lpf_config_t;

/**
 * @brief Opaque handle representing an initialized filter_lpf instance.
 */
typedef struct filter_lpf_t *filter_lpf_handle_t;

/**
 * @brief Initialize the N-D low-pass filter instance.
 *
 * @param[in]  config Pointer to configuration parameters.
 * @param[out] ret_filter Pointer to store returned filter handle.
 * @return filter_lpf_status_t FILTER_LPF_OK on success, or error code.
 */
filter_lpf_status_t filter_lpf_init(const filter_lpf_config_t *config, filter_lpf_handle_t *ret_filter);

/**
 * @brief Deinitialize the filter and release resources.
 *
 * @param[in] filter Filter handle.
 * @return filter_lpf_status_t FILTER_LPF_OK on success, or error code.
 */
filter_lpf_status_t filter_lpf_deinit(filter_lpf_handle_t filter);

/**
 * @brief Reset all filter states to zero.
 *
 * @param[in] filter Initialized filter handle.
 * @return filter_lpf_status_t FILTER_LPF_OK on success, or error code.
 */
filter_lpf_status_t filter_lpf_reset(filter_lpf_handle_t filter);

/**
 * @brief Seed filter states with an initial vector condition.
 *
 * @param[in] filter Initialized filter handle.
 * @param[in] initial_values Array of initial values of length 'dim'.
 * @return filter_lpf_status_t FILTER_LPF_OK on success, or error code.
 */
filter_lpf_status_t filter_lpf_set_state(filter_lpf_handle_t filter, const float *initial_values);

/**
 * @brief Retrieve current filter output vector without processing a new sample.
 *
 * @param[in]  filter Initialized filter handle.
 * @param[out] out_values Array of size 'dim' to store output values.
 * @return filter_lpf_status_t FILTER_LPF_OK on success, or error code.
 */
filter_lpf_status_t filter_lpf_get_output(filter_lpf_handle_t filter, float *out_values);

/**
 * @brief Process an N-dimensional vector through the low-pass filter.
 *
 * @param[in]  filter Initialized filter handle.
 * @param[in]  input Array of size 'dim' with input samples.
 * @param[out] out_filtered Array of size 'dim' for filtered outputs (nullable).
 * @return filter_lpf_status_t FILTER_LPF_OK on success, or error code.
 */
filter_lpf_status_t filter_lpf_process(filter_lpf_handle_t filter, const float *input, float *out_filtered);

/**
 * @brief Convenience function to process a 1D scalar sample (dim must be 1).
 *
 * @param[in]  filter Initialized 1D filter handle.
 * @param[in]  input 1D input sample.
 * @param[out] out_filtered Pointer to store 1D filtered output.
 * @return filter_lpf_status_t FILTER_LPF_OK on success, or error code.
 */
filter_lpf_status_t filter_lpf_process_scalar(filter_lpf_handle_t filter, float input, float *out_filtered);

#ifdef __cplusplus
}
#endif

/** @} */
