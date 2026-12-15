/**
 * @file filter_abg.c
 * @brief N-dimensional Alpha-Beta-Gamma filter implementation.
 */

#include "filter_abg.h"
#include "filter_abg_priv.h"
#include "csc_port.h"
#include <string.h>

#if CSC_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

#define MAX_NEWTON_ITERATIONS 30u
#define NEWTON_TOLERANCE      ((csc_real_t)1e-4)

static csc_status_t calculate_statistical_coefficients(csc_real_t lambda,
                                                       csc_real_t *out_alpha,
                                                       csc_real_t *out_beta,
                                                       csc_real_t *out_gamma)
{
    if (!CSC_ISFINITE(lambda) || lambda <= (csc_real_t)0.0 ||
        out_alpha == NULL || out_beta == NULL || out_gamma == NULL) {
        return CSC_ERR_INVALID_ARG;
    }

    /* Solve Kalata steady-state cubic 2*s^3 + (lambda - 6)*s^2 + (lambda + 6)*s - 2 = 0
     * via Newton-Raphson to obtain the optimal damping factor s in (0, 1). */
    const csc_real_t l1 = lambda - (csc_real_t)6.0;
    const csc_real_t l2 = lambda + (csc_real_t)6.0;

    csc_real_t s = (csc_real_t)0.70710678;

    for (uint32_t iter = 0; iter < MAX_NEWTON_ITERATIONS; ++iter) {
        const csc_real_t f_s = (((csc_real_t)2.0 * s + l1) * s + l2) * s - (csc_real_t)2.0;
        const csc_real_t df_s = ((csc_real_t)6.0 * s + (csc_real_t)2.0 * l1) * s + l2;

        if (CSC_FABS(df_s) < (csc_real_t)1e-7) {
            break;
        }

        const csc_real_t delta = f_s / df_s;
        s -= delta;

        /* Clamp s inside (0, 1) so Newton overshoots cannot yield negative alpha or gamma. */
        if (s <= (csc_real_t)0.0) {
            s = (csc_real_t)1e-4;
        } else if (s >= (csc_real_t)1.0) {
            s = (csc_real_t)0.9999;
        }

        if (CSC_FABS(delta) < NEWTON_TOLERANCE) {
            break;
        }
    }

    const csc_real_t alpha = (csc_real_t)1.0 - (s * s);
    const csc_real_t beta = (csc_real_t)2.0 * (s * s) - (csc_real_t)4.0 * s + (csc_real_t)2.0;

    if (alpha <= (csc_real_t)1e-6) {
        return CSC_ERR_INVALID_STATE;
    }

    *out_alpha = alpha;
    *out_beta = beta;
    *out_gamma = (beta * beta) / alpha;

    return CSC_OK;
}

static csc_status_t filter_abg_setup_instance(struct filter_abg_t *filter,
                                              const filter_abg_config_t *config,
                                              csc_real_t *buffer)
{
    if (!CSC_ISFINITE(config->sample_period_s) || config->sample_period_s <= (csc_real_t)0.0) {
        return CSC_ERR_INVALID_ARG;
    }

    filter->dim = config->dim;
    filter->sample_period_s = config->sample_period_s;

    filter->position     = &buffer[0];
    filter->velocity     = &buffer[config->dim];
    filter->acceleration = &buffer[2u * config->dim];
    filter->alpha        = &buffer[3u * config->dim];
    filter->beta         = &buffer[4u * config->dim];
    filter->gamma        = &buffer[5u * config->dim];

    if (config->mode == FILTER_ABG_INIT_DIRECT) {
        for (size_t i = 0; i < config->dim; ++i) {
            const csc_real_t a = (config->direct.alpha_array != NULL) ? config->direct.alpha_array[i] : config->direct.alpha;
            const csc_real_t b = (config->direct.beta_array != NULL) ? config->direct.beta_array[i] : config->direct.beta;
            const csc_real_t g = (config->direct.gamma_array != NULL) ? config->direct.gamma_array[i] : config->direct.gamma;

            if (!CSC_ISFINITE(a) || !CSC_ISFINITE(b) || !CSC_ISFINITE(g) ||
                a <= (csc_real_t)0.0 || a >= (csc_real_t)1.0 ||
                b <= (csc_real_t)0.0 || g <= (csc_real_t)0.0 ||
                ((csc_real_t)2.0 * a + b + (csc_real_t)0.5 * g) >= (csc_real_t)4.0) {
                return CSC_ERR_INVALID_ARG;
            }

            filter->alpha[i] = a;
            filter->beta[i] = b;
            filter->gamma[i] = g;
        }
    } else if (config->mode == FILTER_ABG_INIT_STATISTICAL) {
        const csc_real_t dt = config->sample_period_s;
        for (size_t i = 0; i < config->dim; ++i) {
            const csc_real_t man = (config->statistical.maneuverability_array != NULL)
                                   ? config->statistical.maneuverability_array[i]
                                   : config->statistical.maneuverability;
            const csc_real_t noise = (config->statistical.measurement_noise_array != NULL)
                                     ? config->statistical.measurement_noise_array[i]
                                     : config->statistical.measurement_noise;

            if (!CSC_ISFINITE(man) || !CSC_ISFINITE(noise) ||
                man <= (csc_real_t)0.0 || noise <= (csc_real_t)0.0) {
                return CSC_ERR_INVALID_ARG;
            }

            const csc_real_t lambda = (dt * dt * man) / noise;
            const csc_status_t st = calculate_statistical_coefficients(lambda,
                                                                     &filter->alpha[i],
                                                                     &filter->beta[i],
                                                                     &filter->gamma[i]);
            if (st != CSC_OK) {
                return st;
            }
        }
    } else {
        return CSC_ERR_INVALID_ARG;
    }

    /* Precompute 0.5*dt^2, 1/dt, and 2/dt^2 so process() executes without divisions. */
    const csc_real_t dt = filter->sample_period_s;
    filter->dt_half_sq = (csc_real_t)0.5 * dt * dt;
    filter->inv_dt = (csc_real_t)1.0 / dt;
    filter->inv_half_dt_sq = (csc_real_t)1.0 / filter->dt_half_sq;

    memset(filter->position, 0, sizeof(csc_real_t) * filter->dim);
    memset(filter->velocity, 0, sizeof(csc_real_t) * filter->dim);
    memset(filter->acceleration, 0, sizeof(csc_real_t) * filter->dim);
    filter->fault_flags = CSC_FAULT_NONE;
    filter->is_initialized = true;

    return CSC_OK;
}

csc_status_t filter_abg_init(filter_abg_storage_t *storage,
                             const filter_abg_config_t *config,
                             filter_abg_handle_t *ret_filter)
{
    if (storage == NULL || config == NULL || ret_filter == NULL ||
        config->dim == 0u || config->memory_buffer == NULL) {
        return CSC_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct filter_abg_t *filter = (struct filter_abg_t *)(void *)storage->bytes;
    filter->internal_buffer = NULL;
    filter->owns_struct = false;

    const csc_status_t status = filter_abg_setup_instance(filter, config, config->memory_buffer);
    if (status != CSC_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_filter = filter;
    return CSC_OK;
}

csc_status_t filter_abg_deinit(filter_abg_handle_t filter)
{
    if (filter == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    filter->is_initialized = false;
    return CSC_OK;
}

#if CSC_ENABLE_DYNAMIC_ALLOC
csc_status_t filter_abg_create(const filter_abg_config_t *config, filter_abg_handle_t *ret_filter)
{
    if (config == NULL || ret_filter == NULL || config->dim == 0u) {
        return CSC_ERR_INVALID_ARG;
    }

    struct filter_abg_t *filter = (struct filter_abg_t *)calloc(1u, sizeof(struct filter_abg_t));
    if (filter == NULL) {
        return CSC_ERR_NO_MEM;
    }

    csc_real_t *buffer = config->memory_buffer;
    if (buffer == NULL) {
        filter->internal_buffer = (csc_real_t *)calloc(FILTER_ABG_BUFFER_SIZE(config->dim), sizeof(csc_real_t));
        if (filter->internal_buffer == NULL) {
            free(filter);
            return CSC_ERR_NO_MEM;
        }
        buffer = filter->internal_buffer;
    }

    filter->owns_struct = true;
    const csc_status_t status = filter_abg_setup_instance(filter, config, buffer);
    if (status != CSC_OK) {
        if (filter->internal_buffer != NULL) {
            free(filter->internal_buffer);
        }
        free(filter);
        return status;
    }

    *ret_filter = filter;
    return CSC_OK;
}

csc_status_t filter_abg_destroy(filter_abg_handle_t filter)
{
    if (filter == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!filter->owns_struct) {
        return CSC_ERR_INVALID_STATE;
    }

    if (filter->internal_buffer != NULL) {
        free(filter->internal_buffer);
        filter->internal_buffer = NULL;
    }
    filter->is_initialized = false;
    free(filter);
    return CSC_OK;
}
#endif

csc_status_t filter_abg_reset(filter_abg_handle_t filter)
{
    if (filter == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    memset(filter->position, 0, sizeof(csc_real_t) * filter->dim);
    memset(filter->velocity, 0, sizeof(csc_real_t) * filter->dim);
    memset(filter->acceleration, 0, sizeof(csc_real_t) * filter->dim);
    filter->fault_flags = CSC_FAULT_NONE;

    return CSC_OK;
}

csc_status_t filter_abg_set_state(filter_abg_handle_t filter,
                                  const csc_real_t *position,
                                  const csc_real_t *velocity,
                                  const csc_real_t *acceleration)
{
    if (filter == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < filter->dim; ++i) {
        if ((position != NULL && !CSC_ISFINITE(position[i])) ||
            (velocity != NULL && !CSC_ISFINITE(velocity[i])) ||
            (acceleration != NULL && !CSC_ISFINITE(acceleration[i]))) {
            return CSC_ERR_NON_FINITE;
        }
    }

    if (position != NULL) {
        memcpy(filter->position, position, sizeof(csc_real_t) * filter->dim);
    }
    if (velocity != NULL) {
        memcpy(filter->velocity, velocity, sizeof(csc_real_t) * filter->dim);
    }
    if (acceleration != NULL) {
        memcpy(filter->acceleration, acceleration, sizeof(csc_real_t) * filter->dim);
    }

    return CSC_OK;
}

csc_status_t filter_abg_set_state_scalar(filter_abg_handle_t filter,
                                         csc_real_t position,
                                         csc_real_t velocity,
                                         csc_real_t acceleration)
{
    if (filter == NULL || filter->dim != 1u) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }
    if (!CSC_ISFINITE(position) || !CSC_ISFINITE(velocity) || !CSC_ISFINITE(acceleration)) {
        return CSC_ERR_NON_FINITE;
    }

    filter->position[0] = position;
    filter->velocity[0] = velocity;
    filter->acceleration[0] = acceleration;

    return CSC_OK;
}

csc_status_t filter_abg_get_state(filter_abg_handle_t filter, filter_abg_output_t *out_state)
{
    if (filter == NULL || out_state == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    if (out_state->position != NULL) {
        memcpy(out_state->position, filter->position, sizeof(csc_real_t) * filter->dim);
    }
    if (out_state->velocity != NULL) {
        memcpy(out_state->velocity, filter->velocity, sizeof(csc_real_t) * filter->dim);
    }
    if (out_state->acceleration != NULL) {
        memcpy(out_state->acceleration, filter->acceleration, sizeof(csc_real_t) * filter->dim);
    }

    return CSC_OK;
}

csc_status_t filter_abg_get_state_scalar(filter_abg_handle_t filter, filter_abg_output_scalar_t *out_state)
{
    if (filter == NULL || out_state == NULL || filter->dim != 1u) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    out_state->position = filter->position[0];
    out_state->velocity = filter->velocity[0];
    out_state->acceleration = filter->acceleration[0];

    return CSC_OK;
}

csc_status_t filter_abg_get_coefficients(filter_abg_handle_t filter, csc_real_t *alpha, csc_real_t *beta, csc_real_t *gamma)
{
    if (filter == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    if (alpha != NULL) {
        memcpy(alpha, filter->alpha, sizeof(csc_real_t) * filter->dim);
    }
    if (beta != NULL) {
        memcpy(beta, filter->beta, sizeof(csc_real_t) * filter->dim);
    }
    if (gamma != NULL) {
        memcpy(gamma, filter->gamma, sizeof(csc_real_t) * filter->dim);
    }

    return CSC_OK;
}

csc_status_t filter_abg_get_fault_flags(filter_abg_handle_t filter, csc_fault_flags_t *out_flags)
{
    if (filter == NULL || out_flags == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    *out_flags = filter->fault_flags;
    return CSC_OK;
}

csc_status_t filter_abg_clear_fault_flags(filter_abg_handle_t filter)
{
    if (filter == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    filter->fault_flags = CSC_FAULT_NONE;
    return CSC_OK;
}

csc_status_t filter_abg_process(filter_abg_handle_t filter,
                                const csc_real_t *raw_position,
                                filter_abg_output_t *out_state)
{
    if (filter == NULL || raw_position == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    const size_t dim = filter->dim;
    for (size_t i = 0; i < dim; ++i) {
        if (!CSC_ISFINITE(raw_position[i])) {
            filter->fault_flags |= CSC_FAULT_NON_FINITE_INPUT;
            csc_port_notify_fault("filter_abg", filter->fault_flags);
            return CSC_ERR_NON_FINITE;
        }
    }

    const csc_real_t dt = filter->sample_period_s;
    const csc_real_t dt_half_sq = filter->dt_half_sq;
    const csc_real_t inv_dt = filter->inv_dt;
    const csc_real_t inv_half_dt_sq = filter->inv_half_dt_sq;

    csc_real_t *out_position = (out_state != NULL) ? out_state->position : NULL;
    csc_real_t *out_velocity = (out_state != NULL) ? out_state->velocity : NULL;
    csc_real_t *out_acceleration = (out_state != NULL) ? out_state->acceleration : NULL;

    for (size_t i = 0; i < dim; ++i) {
        const csc_real_t a = filter->alpha[i];
        const csc_real_t b = filter->beta[i];
        const csc_real_t g = filter->gamma[i];

        const csc_real_t pred_pos = filter->position[i] + (dt * filter->velocity[i]) + (dt_half_sq * filter->acceleration[i]);
        const csc_real_t pred_vel = filter->velocity[i] + (dt * filter->acceleration[i]);
        const csc_real_t residual = raw_position[i] - pred_pos;

        const csc_real_t est_pos = pred_pos + (a * residual);
        const csc_real_t est_vel = pred_vel + (b * inv_dt * residual);
        const csc_real_t est_acc = filter->acceleration[i] + (g * inv_half_dt_sq * residual);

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

    return CSC_OK;
}

csc_status_t filter_abg_process_scalar(filter_abg_handle_t filter,
                                       csc_real_t raw_position,
                                       filter_abg_output_scalar_t *out_state)
{
    if (filter == NULL || filter->dim != 1u) {
        return CSC_ERR_INVALID_ARG;
    }

    filter_abg_output_t vec_out = {
        .position = (out_state != NULL) ? &out_state->position : NULL,
        .velocity = (out_state != NULL) ? &out_state->velocity : NULL,
        .acceleration = (out_state != NULL) ? &out_state->acceleration : NULL
    };
    return filter_abg_process(filter, &raw_position, (out_state != NULL) ? &vec_out : NULL);
}
