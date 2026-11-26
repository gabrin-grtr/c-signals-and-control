/**
 * @file ctrl_imc.h
 * @brief Production-ready, dimension-agnostic Internal Model Control (IMC) for First-Order Systems.
 * @defgroup ctrl_imc Internal Model Control
 * @{
 *
 * Implements a Tustin-discretized Internal Model Controller (IMC) parameterized
 * directly by physical plant parameters:
 *   - Plant static gain (Kp)
 *   - Plant dominant time constant (tau_p)
 *   - Desired closed-loop tuning time constant (tau_c / lambda)
 *   - ESP-IDF standard opaque handle architecture.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CTRL_IMC_BUFFER_SIZE(dim) ((dim) * 6)

/**
 * @brief Status return codes for ctrl_imc.
 */
typedef enum {
    CTRL_IMC_OK = 0,
    CTRL_IMC_ERR_INVALID_ARG = -1,
    CTRL_IMC_ERR_INVALID_STATE = -2,
    CTRL_IMC_ERR_NO_MEM = -3
} ctrl_imc_status_t;

/**
 * @brief Configuration structure for N-dimensional first-order IMC controller.
 */
typedef struct {
    size_t dim;                               /**< Dimension count */
    float sample_period_s;                    /**< Sampling period [s], must be > 0.0 */

    /* Per-channel plant parameters (arrays of size 'dim', or NULL for scalar fallback) */
    const float *plant_gain_array;             /**< Per-channel plant static gain Kp (nullable) */
    const float *plant_time_constant_s_array;  /**< Per-channel plant dominant time constant tau_p [s] (nullable) */
    const float *control_time_constant_s_array;/**< Per-channel desired closed-loop time constant tau_c [s] (nullable) */
    float plant_gain;                          /**< Uniform plant static gain fallback */
    float plant_time_constant_s;               /**< Uniform plant dominant time constant fallback */
    float control_time_constant_s;             /**< Uniform desired closed-loop time constant fallback */

    /* Per-channel saturation limits (arrays of size 'dim', or NULL for scalar fallback) */
    const float *out_min_array;                /**< Per-channel lower saturation limit (nullable) */
    const float *out_max_array;                /**< Per-channel upper saturation limit (nullable) */
    float out_min;                             /**< Uniform lower saturation limit fallback */
    float out_max;                             /**< Uniform upper saturation limit fallback */

    float *memory_buffer;                      /**< Optional caller-allocated array of size CTRL_IMC_BUFFER_SIZE(dim). If NULL, allocated dynamically. */
} ctrl_imc_config_t;

/**
 * @brief Opaque handle representing an IMC controller instance.
 */
typedef struct ctrl_imc_t *ctrl_imc_handle_t;

/**
 * @brief Initialize the N-D first-order IMC controller.
 *
 * @param[in]  config Pointer to configuration parameters.
 * @param[out] ret_imc Pointer to store returned controller handle.
 * @return ctrl_imc_status_t CTRL_IMC_OK on success, or error code.
 */
ctrl_imc_status_t ctrl_imc_init(const ctrl_imc_config_t *config, ctrl_imc_handle_t *ret_imc);

/**
 * @brief Deinitialize IMC controller and release resources.
 *
 * @param[in] imc Initialized IMC controller handle.
 * @return ctrl_imc_status_t CTRL_IMC_OK on success, or error code.
 */
ctrl_imc_status_t ctrl_imc_deinit(ctrl_imc_handle_t imc);

/**
 * @brief Reset controller historical states to zero.
 *
 * @param[in] imc Initialized IMC controller handle.
 * @return ctrl_imc_status_t CTRL_IMC_OK on success, or error code.
 */
ctrl_imc_status_t ctrl_imc_reset(ctrl_imc_handle_t imc);

/**
 * @brief Compute N-dimensional IMC control actions for the current sample.
 *
 * @param[in]  imc Initialized IMC controller handle.
 * @param[in]  references Target reference setpoints (array of size 'dim').
 * @param[in]  feedbacks Current plant feedback measurements (array of size 'dim').
 * @param[out] out_control_signals Saturated control output signals (array of size 'dim').
 * @return ctrl_imc_status_t CTRL_IMC_OK on success, or error code.
 */
ctrl_imc_status_t ctrl_imc_process(ctrl_imc_handle_t imc,
                                   const float *references,
                                   const float *feedbacks,
                                   float *out_control_signals);

/**
 * @brief Convenience function to process a 1D scalar IMC loop (dim must be 1).
 *
 * @param[in]  imc Initialized 1D IMC controller handle.
 * @param[in]  reference Target reference setpoint.
 * @param[in]  feedback Current plant feedback.
 * @param[out] out_control_signal Saturated control output signal.
 * @return ctrl_imc_status_t CTRL_IMC_OK on success, or error code.
 */
ctrl_imc_status_t ctrl_imc_process_scalar(ctrl_imc_handle_t imc,
                                          float reference,
                                          float feedback,
                                          float *out_control_signal);

#ifdef __cplusplus
}
#endif

/** @} */
