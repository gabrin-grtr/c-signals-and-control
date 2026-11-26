/**
 * @file filter_lpf.c
 * @brief Implementation of N-Dimensional, Framework-Agnostic Low-Pass Filter.
 */

#include "filter_lpf.h"
#include "filter_lpf_priv.h"
#include <stdlib.h>
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

filter_lpf_status_t filter_lpf_init(const filter_lpf_config_t *config, filter_lpf_handle_t *ret_filter)
{
    if (config == NULL || ret_filter == NULL || config->dim == 0) {
        return FILTER_LPF_ERR_INVALID_ARG;
    }

    /* Validate parameters before allocating */
    if (config->mode == FILTER_LPF_INIT_DIRECT) {
        if (config->alpha_array != NULL) {
            for (size_t i = 0; i < config->dim; ++i) {
                if (config->alpha_array[i] <= 0.0f || config->alpha_array[i] > 1.0f) {
                    return FILTER_LPF_ERR_INVALID_ARG;
                }
            }
        } else {
            if (config->alpha <= 0.0f || config->alpha > 1.0f) {
                return FILTER_LPF_ERR_INVALID_ARG;
            }
        }
    } else if (config->mode == FILTER_LPF_INIT_CUTOFF) {
        if (config->sample_period_s <= 0.0f) {
            return FILTER_LPF_ERR_INVALID_ARG;
        }
        if (config->cutoff_freq_hz_array != NULL) {
            for (size_t i = 0; i < config->dim; ++i) {
                if (config->cutoff_freq_hz_array[i] <= 0.0f) {
                    return FILTER_LPF_ERR_INVALID_ARG;
                }
                const float omega_c_ts = 2.0f * (float)M_PI * config->cutoff_freq_hz_array[i] * config->sample_period_s;
                const float a = omega_c_ts / (1.0f + omega_c_ts);
                if (a <= 0.0f || a > 1.0f) {
                    return FILTER_LPF_ERR_INVALID_ARG;
                }
            }
        } else {
            if (config->cutoff_freq_hz <= 0.0f) {
                return FILTER_LPF_ERR_INVALID_ARG;
            }
            const float omega_c_ts = 2.0f * (float)M_PI * config->cutoff_freq_hz * config->sample_period_s;
            const float a = omega_c_ts / (1.0f + omega_c_ts);
            if (a <= 0.0f || a > 1.0f) {
                return FILTER_LPF_ERR_INVALID_ARG;
            }
        }
    } else {
        return FILTER_LPF_ERR_INVALID_ARG;
    }

    filter_lpf_handle_t filter = (filter_lpf_handle_t)calloc(1, sizeof(struct filter_lpf_t));
    if (filter == NULL) {
        return FILTER_LPF_ERR_NO_MEM;
    }

    filter->dim = config->dim;
    float *buffer = config->memory_buffer;
    if (buffer == NULL) {
        filter->internal_buffer = (float *)calloc(FILTER_LPF_BUFFER_SIZE(config->dim), sizeof(float));
        if (filter->internal_buffer == NULL) {
            free(filter);
            return FILTER_LPF_ERR_NO_MEM;
        }
        buffer = filter->internal_buffer;
    }

    filter->prev_output = &buffer[0];
    filter->alpha = &buffer[config->dim];

    if (config->mode == FILTER_LPF_INIT_DIRECT) {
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
        if (config->cutoff_freq_hz_array != NULL) {
            for (size_t i = 0; i < config->dim; ++i) {
                const float omega_c_ts = 2.0f * (float)M_PI * config->cutoff_freq_hz_array[i] * config->sample_period_s;
                filter->alpha[i] = omega_c_ts / (1.0f + omega_c_ts);
            }
        } else {
            const float omega_c_ts = 2.0f * (float)M_PI * config->cutoff_freq_hz * config->sample_period_s;
            const float a = omega_c_ts / (1.0f + omega_c_ts);
            for (size_t i = 0; i < config->dim; ++i) {
                filter->alpha[i] = a;
            }
        }
    }

    memset(filter->prev_output, 0, sizeof(float) * filter->dim);
    filter->is_initialized = true;

    *ret_filter = filter;
    return FILTER_LPF_OK;
}

filter_lpf_status_t filter_lpf_deinit(filter_lpf_handle_t filter)
{
    if (filter == NULL) {
        return FILTER_LPF_ERR_INVALID_ARG;
    }
    filter->is_initialized = false;
    if (filter->internal_buffer != NULL) {
        free(filter->internal_buffer);
        filter->internal_buffer = NULL;
    }
    free(filter);
    return FILTER_LPF_OK;
}

filter_lpf_status_t filter_lpf_reset(filter_lpf_handle_t filter)
{
    if (filter == NULL) {
        return FILTER_LPF_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_LPF_ERR_INVALID_STATE;
    }

    memset(filter->prev_output, 0, sizeof(float) * filter->dim);
    return FILTER_LPF_OK;
}

filter_lpf_status_t filter_lpf_set_state(filter_lpf_handle_t filter, const float *initial_values)
{
    if (filter == NULL || initial_values == NULL) {
        return FILTER_LPF_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_LPF_ERR_INVALID_STATE;
    }

    memcpy(filter->prev_output, initial_values, sizeof(float) * filter->dim);
    return FILTER_LPF_OK;
}

filter_lpf_status_t filter_lpf_get_output(filter_lpf_handle_t filter, float *out_values)
{
    if (filter == NULL || out_values == NULL) {
        return FILTER_LPF_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_LPF_ERR_INVALID_STATE;
    }

    memcpy(out_values, filter->prev_output, sizeof(float) * filter->dim);
    return FILTER_LPF_OK;
}

filter_lpf_status_t filter_lpf_process(filter_lpf_handle_t filter, const float *input, float *out_filtered)
{
    if (filter == NULL || input == NULL) {
        return FILTER_LPF_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return FILTER_LPF_ERR_INVALID_STATE;
    }

    const size_t dim = filter->dim;

    for (size_t i = 0; i < dim; ++i) {
        const float a = filter->alpha[i];
        const float y = (a * input[i]) + ((1.0f - a) * filter->prev_output[i]);
        filter->prev_output[i] = y;

        if (out_filtered != NULL) {
            out_filtered[i] = y;
        }
    }

    return FILTER_LPF_OK;
}

filter_lpf_status_t filter_lpf_process_scalar(filter_lpf_handle_t filter, float input, float *out_filtered)
{
    if (filter == NULL || filter->dim != 1) {
        return FILTER_LPF_ERR_INVALID_ARG;
    }
    return filter_lpf_process(filter, &input, out_filtered);
}
