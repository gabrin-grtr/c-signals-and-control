/**
 * @file filter_abg.h
 * @brief Production-ready, dimension-agnostic Alpha-Beta-Gamma (ABG) tracking filter.
 * @defgroup dsp_filter_abg Alpha-Beta-Gamma Filter
 * @{
 *
 * Implements a steady-state observer for tracking position, velocity, and acceleration
 * from noisy position observations.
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

#define FILTER_ABG_BUFFER_SIZE(dim) ((dim) * 6)

/**
 * @brief Status return codes for filter_abg.
 */
typedef enum {
    FILTER_ABG_OK = 0,
    FILTER_ABG_ERR_INVALID_ARG = -1,
    FILTER_ABG_ERR_INVALID_STATE = -2,
    FILTER_ABG_ERR_NO_MEM = -3
} filter_abg_status_t;

/**
 * @brief Initialization mode for the Alpha-Beta-Gamma filter.
 */
typedef enum {
    FILTER_ABG_INIT_DIRECT = 0,   /**< Explicit alpha, beta, gamma values */
    FILTER_ABG_INIT_STATISTICAL   /**< Derived from maneuverability and noise models */
} filter_abg_init_mode_t;

/**
 * @brief Configuration structure for N-dimensional Alpha-Beta-Gamma filter.
 */
typedef struct {
    size_t dim;                   /**< Dimension count */
    filter_abg_init_mode_t mode;  /**< Initialization mode */
    float sample_period_s;        /**< Sampling period [s], must be > 0.0 */

    /* Mode: FILTER_ABG_INIT_DIRECT */
    struct {
        const float *alpha_array; /**< Per-channel alpha (size dim, nullable) */
        const float *beta_array;  /**< Per-channel beta (size dim, nullable) */
        const float *gamma_array; /**< Per-channel gamma (size dim, nullable) */
        float alpha;              /**< Uniform position correction fallback (0.0 < alpha < 1.0) */
        float beta;               /**< Uniform velocity correction fallback (beta > 0.0) */
        float gamma;              /**< Uniform acceleration correction fallback (gamma > 0.0) */
    } direct;

    /* Mode: FILTER_ABG_INIT_STATISTICAL */
    struct {
        const float *maneuverability_array;   /**< Per-channel maneuverability (size dim, nullable) */
        const float *measurement_noise_array; /**< Per-channel measurement noise (size dim, nullable) */
        float maneuverability;                /**< Uniform maneuverability index fallback */
        float measurement_noise;              /**< Uniform measurement noise variance fallback, must be > 0.0 */
    } statistical;

    float *memory_buffer;         /**< Optional caller-allocated array of size FILTER_ABG_BUFFER_SIZE(dim). If NULL, allocated internally */
} filter_abg_config_t;

/**
 * @brief Output / state representation for N-dimensional Alpha-Beta-Gamma filter.
 *
 * Pointers are caller-allocated buffers of size 'dim'. Any pointer may be NULL
 * if that specific kinematic derivative is not required by the caller.
 */
typedef struct {
    float *position;     /**< Pointer to filtered position array (size dim, nullable) */
    float *velocity;     /**< Pointer to filtered velocity array (size dim, nullable) */
    float *acceleration; /**< Pointer to filtered acceleration array (size dim, nullable) */
} filter_abg_output_t;

/**
 * @brief Output / state representation for 1-dimensional (scalar) Alpha-Beta-Gamma filter.
 */
typedef struct {
    float position;      /**< Filtered scalar position */
    float velocity;      /**< Filtered scalar velocity */
    float acceleration;  /**< Filtered scalar acceleration */
} filter_abg_output_scalar_t;

/* Type aliases for semantic convenience and state representation */
typedef filter_abg_output_t filter_abg_output_nd_t;
typedef filter_abg_output_t filter_abg_state_nd_t;
typedef filter_abg_output_scalar_t filter_abg_output_1d_t;
typedef filter_abg_output_scalar_t filter_abg_state_1d_t;

/**
 * @brief Opaque handle representing an initialized filter_abg instance.
 */
typedef struct filter_abg_t *filter_abg_handle_t;

/**
 * @brief Initialize the N-D Alpha-Beta-Gamma filter instance.
 *
 * @param[in]  config Pointer to configuration parameters.
 * @param[out] ret_filter Pointer to store returned filter handle.
 * @return filter_abg_status_t FILTER_ABG_OK on success, or error code.
 */
filter_abg_status_t filter_abg_init(const filter_abg_config_t *config, filter_abg_handle_t *ret_filter);

/**
 * @brief Deinitialize the filter and release resources.
 *
 * @param[in] filter Filter handle.
 * @return filter_abg_status_t FILTER_ABG_OK on success, or error code.
 */
filter_abg_status_t filter_abg_deinit(filter_abg_handle_t filter);

/**
 * @brief Reset all state estimates (pos, vel, acc) to zero.
 *
 * @param[in] filter Initialized filter handle.
 * @return filter_abg_status_t FILTER_ABG_OK on success, or error code.
 */
filter_abg_status_t filter_abg_reset(filter_abg_handle_t filter);

/**
 * @brief Seed filter state with explicit initial vectors.
 *
 * @param[in] filter Initialized filter handle.
 * @param[in] position Initial positions array of size 'dim' (nullable).
 * @param[in] velocity Initial velocities array of size 'dim' (nullable).
 * @param[in] acceleration Initial accelerations array of size 'dim' (nullable).
 * @return filter_abg_status_t FILTER_ABG_OK on success, or error code.
 */
filter_abg_status_t filter_abg_set_state(filter_abg_handle_t filter,
                                         const float *position,
                                         const float *velocity,
                                         const float *acceleration);

/**
 * @brief Seed 1D scalar filter state with explicit initial values.
 *
 * @param[in] filter       Initialized 1D filter handle.
 * @param[in] position     Initial scalar position.
 * @param[in] velocity     Initial scalar velocity.
 * @param[in] acceleration Initial scalar acceleration.
 * @return filter_abg_status_t FILTER_ABG_OK on success, or error code.
 */
filter_abg_status_t filter_abg_set_state_scalar(filter_abg_handle_t filter,
                                                float position,
                                                float velocity,
                                                float acceleration);

/**
 * @brief Retrieve current filter state estimates for N-D filter.
 *
 * @param[in]  filter    Initialized filter handle.
 * @param[out] out_state Output structure with caller-allocated arrays of size 'dim'.
 * @return filter_abg_status_t FILTER_ABG_OK on success, or error code.
 */
filter_abg_status_t filter_abg_get_state(filter_abg_handle_t filter,
                                         filter_abg_output_t *out_state);

/**
 * @brief Retrieve current filter state estimates for 1D scalar filter.
 *
 * @param[in]  filter    Initialized 1D filter handle.
 * @param[out] out_state Output structure receiving scalar states.
 * @return filter_abg_status_t FILTER_ABG_OK on success, or error code.
 */
filter_abg_status_t filter_abg_get_state_scalar(filter_abg_handle_t filter,
                                                filter_abg_output_scalar_t *out_state);

/**
 * @brief Retrieve computed filter coefficients (alpha, beta, gamma).
 *
 * @param[in]  filter Initialized filter handle.
 * @param[out] alpha Alpha coefficient array of size 'dim' (nullable).
 * @param[out] beta Beta coefficient array of size 'dim' (nullable).
 * @param[out] gamma Gamma coefficient array of size 'dim' (nullable).
 * @return filter_abg_status_t FILTER_ABG_OK on success, or error code.
 */
filter_abg_status_t filter_abg_get_coefficients(filter_abg_handle_t filter,
                                                float *alpha,
                                                float *beta,
                                                float *gamma);

/**
 * @brief Process an N-dimensional position vector and update estimates.
 *
 * @param[in]  filter       Initialized filter handle.
 * @param[in]  raw_position Array of size 'dim' with measured positions.
 * @param[out] out_state    Output structure with caller-allocated arrays of size 'dim' (nullable).
 * @return filter_abg_status_t FILTER_ABG_OK on success, or error code.
 */
filter_abg_status_t filter_abg_process(filter_abg_handle_t filter,
                                       const float *raw_position,
                                       filter_abg_output_t *out_state);

/**
 * @brief Convenience function to process a 1D scalar measurement (dim must be 1).
 *
 * @param[in]  filter       Initialized 1D filter handle.
 * @param[in]  raw_position 1D position measurement.
 * @param[out] out_state    Output structure receiving scalar filtered states (nullable).
 * @return filter_abg_status_t FILTER_ABG_OK on success, or error code.
 */
filter_abg_status_t filter_abg_process_scalar(filter_abg_handle_t filter,
                                              float raw_position,
                                              filter_abg_output_scalar_t *out_state);

#ifdef __cplusplus
}
#endif

/** @} */
