/**
 * @file filter_abg.c
 * @brief Implementation of N-Dimensional, Framework-Agnostic Alpha-Beta-Gamma filter.
 */

#include "filter_abg.h"
#include "filter_abg_priv.h"
#include <stdlib.h>
#include <math.h>
#include <string.h>

#define MAX_NEWTON_ITERATIONS 30
#define NEWTON_TOLERANCE      1e-4f

static filter_abg_status_t calculate_statistical_coefficients(float lambda, float *out_alpha, float *out_beta, float *out_gamma)
{
    if (lambda <= 0.0f || out_alpha == NULL || out_beta == NULL || out_gamma == NULL) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }

    const float l1 = lambda - 6.0f;
    const float l2 = lambda + 6.0f;

    float s = 0.70710678f;

    for (uint32_t iter = 0; iter < MAX_NEWTON_ITERATIONS; ++iter) {
        const float f_s = ((2.0f * s + l1) * s + l2) * s - 2.0f;
        const float df_s = (6.0f * s + 2.0f * l1) * s + l2;

        if (fabsf(df_s) < 1e-7f) {
            break;
        }

        const float delta = f_s / df_s;
        s -= delta;

        if (s <= 0.0f) {
            s = 1e-4f;
        } else if (s >= 1.0f) {
            s = 0.9999f;
        }

        if (fabsf(delta) < NEWTON_TOLERANCE) {
            break;
        }
    }

    const float alpha = 1.0f - (s * s);
    const float beta = 2.0f * (s * s) - 4.0f * s + 2.0f;
    
    if (alpha <= 1e-6f) {
        return FILTER_ABG_ERR_INVALID_STATE;
    }

    const float gamma = (beta * beta) / alpha;

    *out_alpha = alpha;
    *out_beta = beta;
    *out_gamma = gamma;

    return FILTER_ABG_OK;
}

filter_abg_status_t filter_abg_init(const filter_abg_config_t *config, filter_abg_handle_t *ret_filter)
{
    if (config == NULL || ret_filter == NULL || config->dim == 0) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }

    if (config->sample_period_s <= 0.0f) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }

    /* Parameter validation */
    if (config->mode == FILTER_ABG_INIT_DIRECT) {
        for (size_t i = 0; i < config->dim; ++i) {
            const float a = (config->direct.alpha_array != NULL) ? config->direct.alpha_array[i] : config->direct.alpha;
            const float b = (config->direct.beta_array != NULL) ? config->direct.beta_array[i] : config->direct.beta;
            const float g = (config->direct.gamma_array != NULL) ? config->direct.gamma_array[i] : config->direct.gamma;

            if (a <= 0.0f || a >= 1.0f || b <= 0.0f || g <= 0.0f) {
                return FILTER_ABG_ERR_INVALID_ARG;
            }

            if ((2.0f * a + b + 0.5f * g) >= 4.0f) {
                return FILTER_ABG_ERR_INVALID_ARG;
            }
        }
    } else if (config->mode == FILTER_ABG_INIT_STATISTICAL) {
        for (size_t i = 0; i < config->dim; ++i) {
            const float man = (config->statistical.maneuverability_array != NULL) ? config->statistical.maneuverability_array[i] : config->statistical.maneuverability;
            const float noise = (config->statistical.measurement_noise_array != NULL) ? config->statistical.measurement_noise_array[i] : config->statistical.measurement_noise;

            if (man <= 0.0f || noise <= 0.0f) {
                return FILTER_ABG_ERR_INVALID_ARG;
            }
        }
    } else {
        return FILTER_ABG_ERR_INVALID_ARG;
    }

    filter_abg_handle_t filter = (filter_abg_handle_t)calloc(1, sizeof(struct filter_abg_t));
    if (filter == NULL) {
        return FILTER_ABG_ERR_NO_MEM;
    }

    filter->dim = config->dim;
    filter->sample_period_s = config->sample_period_s;

    float *buffer = config->memory_buffer;
    if (buffer == NULL) {
        filter->internal_buffer = (float *)calloc(FILTER_ABG_BUFFER_SIZE(config->dim), sizeof(float));
        if (filter->internal_buffer == NULL) {
            free(filter);
            return FILTER_ABG_ERR_NO_MEM;
        }
        buffer = filter->internal_buffer;
    }

    /* Partition buffer into position, velocity, acceleration, alpha, beta, gamma */
    filter->position     = &buffer[0];
    filter->velocity     = &buffer[config->dim];
    filter->acceleration = &buffer[2 * config->dim];
    filter->alpha        = &buffer[3 * config->dim];
    filter->beta         = &buffer[4 * config->dim];
    filter->gamma        = &buffer[5 * config->dim];

    if (config->mode == FILTER_ABG_INIT_DIRECT) {
        for (size_t i = 0; i < config->dim; ++i) {
            const float a = (config->direct.alpha_array != NULL) ? config->direct.alpha_array[i] : config->direct.alpha;
            const float b = (config->direct.beta_array != NULL) ? config->direct.beta_array[i] : config->direct.beta;
            const float g = (config->direct.gamma_array != NULL) ? config->direct.gamma_array[i] : config->direct.gamma;

            filter->alpha[i] = a;
            filter->beta[i] = b;
            filter->gamma[i] = g;
        }
    } else {
        const float dt = config->sample_period_s;
        for (size_t i = 0; i < config->dim; ++i) {
            const float man = (config->statistical.maneuverability_array != NULL) ? config->statistical.maneuverability_array[i] : config->statistical.maneuverability;
            const float noise = (config->statistical.measurement_noise_array != NULL) ? config->statistical.measurement_noise_array[i] : config->statistical.measurement_noise;
            const float lambda = (dt * dt * man) / noise;

            filter_abg_status_t status = calculate_statistical_coefficients(lambda, &filter->alpha[i], &filter->beta[i], &filter->gamma[i]);
            if (status != FILTER_ABG_OK) {
                if (filter->internal_buffer != NULL) {
                    free(filter->internal_buffer);
                }
                free(filter);
                return status;
            }
        }
    }

    const float dt = filter->sample_period_s;
    filter->dt_half_sq = 0.5f * dt * dt;
    filter->inv_dt = 1.0f / dt;
    filter->inv_half_dt_sq = 1.0f / filter->dt_half_sq;

    memset(filter->position, 0, sizeof(float) * filter->dim);
    memset(filter->velocity, 0, sizeof(float) * filter->dim);
    memset(filter->acceleration, 0, sizeof(float) * filter->dim);
    filter->is_initialized = true;

    *ret_filter = filter;
    return FILTER_ABG_OK;
}

filter_abg_status_t filter_abg_deinit(filter_abg_handle_t filter)
{
    if (filter == NULL) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }
    filter->is_initialized = false;
    if (filter->internal_buffer != NULL) {
        free(filter->internal_buffer);
        filter->internal_buffer = NULL;
    }
    free(filter);
    return FILTER_ABG_OK;
}

filter_abg_status_t filter_abg_reset(filter_abg_handle_t filter)
{
    if (filter == NULL) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_ABG_ERR_INVALID_STATE;
    }

    memset(filter->position, 0, sizeof(float) * filter->dim);
    memset(filter->velocity, 0, sizeof(float) * filter->dim);
    memset(filter->acceleration, 0, sizeof(float) * filter->dim);

    return FILTER_ABG_OK;
}

filter_abg_status_t filter_abg_set_state(filter_abg_handle_t filter,
                                         const float *position,
                                         const float *velocity,
                                         const float *acceleration)
{
    if (filter == NULL) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_ABG_ERR_INVALID_STATE;
    }

    if (position != NULL) {
        memcpy(filter->position, position, sizeof(float) * filter->dim);
    }
    if (velocity != NULL) {
        memcpy(filter->velocity, velocity, sizeof(float) * filter->dim);
    }
    if (acceleration != NULL) {
        memcpy(filter->acceleration, acceleration, sizeof(float) * filter->dim);
    }

    return FILTER_ABG_OK;
}

filter_abg_status_t filter_abg_set_state_scalar(filter_abg_handle_t filter,
                                                float position,
                                                float velocity,
                                                float acceleration)
{
    if (filter == NULL || filter->dim != 1) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_ABG_ERR_INVALID_STATE;
    }

    filter->position[0] = position;
    filter->velocity[0] = velocity;
    filter->acceleration[0] = acceleration;

    return FILTER_ABG_OK;
}

filter_abg_status_t filter_abg_get_state(filter_abg_handle_t filter,
                                         filter_abg_output_t *out_state)
{
    if (filter == NULL || out_state == NULL) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_ABG_ERR_INVALID_STATE;
    }

    if (out_state->position != NULL) {
        memcpy(out_state->position, filter->position, sizeof(float) * filter->dim);
    }
    if (out_state->velocity != NULL) {
        memcpy(out_state->velocity, filter->velocity, sizeof(float) * filter->dim);
    }
    if (out_state->acceleration != NULL) {
        memcpy(out_state->acceleration, filter->acceleration, sizeof(float) * filter->dim);
    }

    return FILTER_ABG_OK;
}

filter_abg_status_t filter_abg_get_state_scalar(filter_abg_handle_t filter,
                                                filter_abg_output_scalar_t *out_state)
{
    if (filter == NULL || out_state == NULL || filter->dim != 1) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_ABG_ERR_INVALID_STATE;
    }

    out_state->position = filter->position[0];
    out_state->velocity = filter->velocity[0];
    out_state->acceleration = filter->acceleration[0];

    return FILTER_ABG_OK;
}

filter_abg_status_t filter_abg_get_coefficients(filter_abg_handle_t filter, float *alpha, float *beta, float *gamma)
{
    if (filter == NULL) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_ABG_ERR_INVALID_STATE;
    }

    if (alpha != NULL) {
        memcpy(alpha, filter->alpha, sizeof(float) * filter->dim);
    }
    if (beta != NULL) {
        memcpy(beta, filter->beta, sizeof(float) * filter->dim);
    }
    if (gamma != NULL) {
        memcpy(gamma, filter->gamma, sizeof(float) * filter->dim);
    }

    return FILTER_ABG_OK;
}

filter_abg_status_t filter_abg_process(filter_abg_handle_t filter,
                                       const float *raw_position,
                                       filter_abg_output_t *out_state)
{
    if (filter == NULL || raw_position == NULL) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_ABG_ERR_INVALID_STATE;
    }

    const float dt = filter->sample_period_s;
    const float dt_half_sq = filter->dt_half_sq;
    const float inv_dt = filter->inv_dt;
    const float inv_half_dt_sq = filter->inv_half_dt_sq;
    const size_t dim = filter->dim;

    float *out_position = (out_state != NULL) ? out_state->position : NULL;
    float *out_velocity = (out_state != NULL) ? out_state->velocity : NULL;
    float *out_acceleration = (out_state != NULL) ? out_state->acceleration : NULL;

    for (size_t i = 0; i < dim; ++i) {
        const float a = filter->alpha[i];
        const float b = filter->beta[i];
        const float g = filter->gamma[i];

        /* Prediction */
        const float pred_pos = filter->position[i] + (dt * filter->velocity[i]) + (dt_half_sq * filter->acceleration[i]);
        const float pred_vel = filter->velocity[i] + (dt * filter->acceleration[i]);

        /* Innovation */
        const float residual = raw_position[i] - pred_pos;

        /* Update */
        const float est_pos = pred_pos + (a * residual);
        const float est_vel = pred_vel + (b * inv_dt * residual);
        const float est_acc = filter->acceleration[i] + (g * inv_half_dt_sq * residual);

        filter->position[i] = est_pos;
        filter->velocity[i] = est_vel;
        filter->acceleration[i] = est_acc;

        if (out_position != NULL) {
            out_position[i] = est_pos;
        }
        if (out_velocity != NULL) {
            out_velocity[i] = est_vel;
        }
        if (out_acceleration != NULL) {
            out_acceleration[i] = est_acc;
        }
    }

    return FILTER_ABG_OK;
}

filter_abg_status_t filter_abg_process_scalar(filter_abg_handle_t filter,
                                              float raw_position,
                                              filter_abg_output_scalar_t *out_state)
{
    if (filter == NULL || filter->dim != 1) {
        return FILTER_ABG_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_ABG_ERR_INVALID_STATE;
    }

    const float dt = filter->sample_period_s;
    const float dt_half_sq = filter->dt_half_sq;
    const float inv_dt = filter->inv_dt;
    const float inv_half_dt_sq = filter->inv_half_dt_sq;

    const float a = filter->alpha[0];
    const float b = filter->beta[0];
    const float g = filter->gamma[0];

    /* Prediction */
    const float pred_pos = filter->position[0] + (dt * filter->velocity[0]) + (dt_half_sq * filter->acceleration[0]);
    const float pred_vel = filter->velocity[0] + (dt * filter->acceleration[0]);

    /* Innovation */
    const float residual = raw_position - pred_pos;

    /* Update */
    const float est_pos = pred_pos + (a * residual);
    const float est_vel = pred_vel + (b * inv_dt * residual);
    const float est_acc = filter->acceleration[0] + (g * inv_half_dt_sq * residual);

    filter->position[0] = est_pos;
    filter->velocity[0] = est_vel;
    filter->acceleration[0] = est_acc;

    if (out_state != NULL) {
        out_state->position = est_pos;
        out_state->velocity = est_vel;
        out_state->acceleration = est_acc;
    }

    return FILTER_ABG_OK;
}
