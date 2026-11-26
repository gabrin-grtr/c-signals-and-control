/**
 * @file ctrl_imc.c
 * @brief Implementation of N-Dimensional, Framework-Agnostic First-Order IMC.
 */

#include "ctrl_imc.h"
#include "ctrl_imc_priv.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

ctrl_imc_status_t ctrl_imc_init(const ctrl_imc_config_t *config, ctrl_imc_handle_t *ret_imc)
{
    if (config == NULL || ret_imc == NULL || config->dim == 0) {
        return CTRL_IMC_ERR_INVALID_ARG;
    }

    if (config->sample_period_s <= 0.0f) {
        return CTRL_IMC_ERR_INVALID_ARG;
    }

    struct ctrl_imc_t *dev = (struct ctrl_imc_t *)calloc(1, sizeof(struct ctrl_imc_t));
    if (dev == NULL) {
        return CTRL_IMC_ERR_NO_MEM;
    }

    float *buf = config->memory_buffer;
    if (buf == NULL) {
        dev->internal_buffer = (float *)calloc(CTRL_IMC_BUFFER_SIZE(config->dim), sizeof(float));
        if (dev->internal_buffer == NULL) {
            free(dev);
            return CTRL_IMC_ERR_NO_MEM;
        }
        buf = dev->internal_buffer;
    }

    dev->dim = config->dim;

    /* Partition buffer into historical states and per-channel coefficients */
    dev->prev_output = &buf[0];
    dev->prev_error  = &buf[config->dim];
    dev->k1          = &buf[2 * config->dim];
    dev->k2          = &buf[3 * config->dim];
    dev->out_min     = &buf[4 * config->dim];
    dev->out_max     = &buf[5 * config->dim];

    for (size_t i = 0; i < config->dim; ++i) {
        const float kp = (config->plant_gain_array != NULL) ? config->plant_gain_array[i] : config->plant_gain;
        const float tau_p = (config->plant_time_constant_s_array != NULL) ? config->plant_time_constant_s_array[i] : config->plant_time_constant_s;
        const float tau_c = (config->control_time_constant_s_array != NULL) ? config->control_time_constant_s_array[i] : config->control_time_constant_s;
        const float o_min = (config->out_min_array != NULL) ? config->out_min_array[i] : config->out_min;
        const float o_max = (config->out_max_array != NULL) ? config->out_max_array[i] : config->out_max;

        if (fabsf(kp) < 1e-6f || tau_p <= 0.0f || tau_c <= 0.0f || o_max <= o_min) {
            if (dev->internal_buffer) free(dev->internal_buffer);
            free(dev);
            return CTRL_IMC_ERR_INVALID_ARG;
        }

        const float aux1 = tau_c * kp;
        const float aux2 = config->sample_period_s / (aux1 * 2.0f);
        const float aux3 = tau_p / aux1;

        dev->k1[i] = aux2 + aux3;
        dev->k2[i] = aux2 - aux3;
        dev->out_min[i] = o_min;
        dev->out_max[i] = o_max;
    }

    memset(dev->prev_output, 0, sizeof(float) * dev->dim);
    memset(dev->prev_error, 0, sizeof(float) * dev->dim);
    dev->is_initialized = true;

    *ret_imc = dev;
    return CTRL_IMC_OK;
}

ctrl_imc_status_t ctrl_imc_deinit(ctrl_imc_handle_t imc)
{
    if (imc == NULL) {
        return CTRL_IMC_ERR_INVALID_ARG;
    }

    if (imc->internal_buffer != NULL) {
        free(imc->internal_buffer);
    }
    imc->is_initialized = false;
    free(imc);
    return CTRL_IMC_OK;
}

ctrl_imc_status_t ctrl_imc_reset(ctrl_imc_handle_t imc)
{
    if (imc == NULL) {
        return CTRL_IMC_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return CTRL_IMC_ERR_INVALID_STATE;
    }

    memset(imc->prev_output, 0, sizeof(float) * imc->dim);
    memset(imc->prev_error, 0, sizeof(float) * imc->dim);

    return CTRL_IMC_OK;
}

ctrl_imc_status_t ctrl_imc_process(ctrl_imc_handle_t imc,
                                   const float *references,
                                   const float *feedbacks,
                                   float *out_control_signals)
{
    if (imc == NULL || references == NULL || feedbacks == NULL || out_control_signals == NULL) {
        return CTRL_IMC_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return CTRL_IMC_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < imc->dim; ++i) {
        const float r = references[i];
        const float y = feedbacks[i];
        const float e = r - y;

        /* Tustin difference equation: u[k] = u[k-1] + k1*e[k] + k2*e[k-1] */
        const float u_raw = imc->prev_output[i] + (imc->k1[i] * e) + (imc->k2[i] * imc->prev_error[i]);

        /* Output saturation */
        float u_sat = u_raw;
        if (u_sat > imc->out_max[i]) {
            u_sat = imc->out_max[i];
        } else if (u_sat < imc->out_min[i]) {
            u_sat = imc->out_min[i];
        }

        out_control_signals[i] = u_sat;

        /* Update internal memory states */
        imc->prev_output[i] = u_sat;
        imc->prev_error[i]  = e;
    }

    return CTRL_IMC_OK;
}

ctrl_imc_status_t ctrl_imc_process_scalar(ctrl_imc_handle_t imc,
                                          float reference,
                                          float feedback,
                                          float *out_control_signal)
{
    if (imc == NULL || imc->dim != 1) {
        return CTRL_IMC_ERR_INVALID_ARG;
    }

    return ctrl_imc_process(imc, &reference, &feedback, out_control_signal);
}
