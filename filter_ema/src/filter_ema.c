/**
 * @file filter_ema.c
 * @brief Implementation of N-Dimensional, Framework-Agnostic EMA Filter.
 */

#include "filter_ema.h"
#include "filter_ema_priv.h"
#include <stdlib.h>
#include <string.h>

filter_ema_status_t filter_ema_init(const filter_ema_config_t *config, filter_ema_handle_t *ret_filter)
{
    if (config == NULL || ret_filter == NULL || config->dim == 0) {
        return FILTER_EMA_ERR_INVALID_ARG;
    }

    /* Validate parameters before allocating */
    if (config->mode == FILTER_EMA_INIT_ALPHA) {
        if (config->alpha_array != NULL) {
            for (size_t i = 0; i < config->dim; ++i) {
                if (config->alpha_array[i] <= 0.0f || config->alpha_array[i] > 1.0f) {
                    return FILTER_EMA_ERR_INVALID_ARG;
                }
            }
        } else {
            if (config->alpha <= 0.0f || config->alpha > 1.0f) {
                return FILTER_EMA_ERR_INVALID_ARG;
            }
        }
    } else if (config->mode == FILTER_EMA_INIT_WINDOW) {
        if (config->window_samples_array != NULL) {
            for (size_t i = 0; i < config->dim; ++i) {
                if (config->window_samples_array[i] < 1) {
                    return FILTER_EMA_ERR_INVALID_ARG;
                }
            }
        } else {
            if (config->window_samples < 1) {
                return FILTER_EMA_ERR_INVALID_ARG;
            }
        }
    } else {
        return FILTER_EMA_ERR_INVALID_ARG;
    }

    filter_ema_handle_t filter = (filter_ema_handle_t)calloc(1, sizeof(struct filter_ema_t));
    if (filter == NULL) {
        return FILTER_EMA_ERR_NO_MEM;
    }

    filter->dim = config->dim;
    float *buffer = config->memory_buffer;
    if (buffer == NULL) {
        filter->internal_buffer = (float *)calloc(FILTER_EMA_BUFFER_SIZE(config->dim), sizeof(float));
        if (filter->internal_buffer == NULL) {
            free(filter);
            return FILTER_EMA_ERR_NO_MEM;
        }
        buffer = filter->internal_buffer;
    }

    filter->average = &buffer[0];
    filter->alpha = &buffer[config->dim];

    if (config->mode == FILTER_EMA_INIT_ALPHA) {
        if (config->alpha_array != NULL) {
            for (size_t i = 0; i < config->dim; ++i) {
                filter->alpha[i] = config->alpha_array[i];
            }
        } else {
            for (size_t i = 0; i < config->dim; ++i) {
                filter->alpha[i] = config->alpha;
            }
        }
    } else {
        if (config->window_samples_array != NULL) {
            for (size_t i = 0; i < config->dim; ++i) {
                filter->alpha[i] = 2.0f / ((float)config->window_samples_array[i] + 1.0f);
            }
        } else {
            const float a = 2.0f / ((float)config->window_samples + 1.0f);
            for (size_t i = 0; i < config->dim; ++i) {
                filter->alpha[i] = a;
            }
        }
    }

    memset(filter->average, 0, sizeof(float) * filter->dim);
    filter->is_initialized = true;

    *ret_filter = filter;
    return FILTER_EMA_OK;
}

filter_ema_status_t filter_ema_deinit(filter_ema_handle_t filter)
{
    if (filter == NULL) {
        return FILTER_EMA_ERR_INVALID_ARG;
    }
    filter->is_initialized = false;
    if (filter->internal_buffer != NULL) {
        free(filter->internal_buffer);
        filter->internal_buffer = NULL;
    }
    free(filter);
    return FILTER_EMA_OK;
}

filter_ema_status_t filter_ema_reset(filter_ema_handle_t filter)
{
    if (filter == NULL) {
        return FILTER_EMA_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_EMA_ERR_INVALID_STATE;
    }

    memset(filter->average, 0, sizeof(float) * filter->dim);
    return FILTER_EMA_OK;
}

filter_ema_status_t filter_ema_set_state(filter_ema_handle_t filter, const float *initial_values)
{
    if (filter == NULL || initial_values == NULL) {
        return FILTER_EMA_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_EMA_ERR_INVALID_STATE;
    }

    memcpy(filter->average, initial_values, sizeof(float) * filter->dim);
    return FILTER_EMA_OK;
}

filter_ema_status_t filter_ema_get_average(filter_ema_handle_t filter, float *out_averages)
{
    if (filter == NULL || out_averages == NULL) {
        return FILTER_EMA_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_EMA_ERR_INVALID_STATE;
    }

    memcpy(out_averages, filter->average, sizeof(float) * filter->dim);
    return FILTER_EMA_OK;
}

filter_ema_status_t filter_ema_process(filter_ema_handle_t filter, const float *samples, float *out_averages)
{
    if (filter == NULL || samples == NULL) {
        return FILTER_EMA_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_EMA_ERR_INVALID_STATE;
    }

    const size_t dim = filter->dim;

    for (size_t i = 0; i < dim; ++i) {
        const float a = filter->alpha[i];
        const float avg = (a * samples[i]) + ((1.0f - a) * filter->average[i]);
        filter->average[i] = avg;

        if (out_averages != NULL) {
            out_averages[i] = avg;
        }
    }

    return FILTER_EMA_OK;
}

filter_ema_status_t filter_ema_process_scalar(filter_ema_handle_t filter, float sample, float *out_average)
{
    if (filter == NULL || filter->dim != 1) {
        return FILTER_EMA_ERR_INVALID_ARG;
    }
    return filter_ema_process(filter, &sample, out_average);
}
