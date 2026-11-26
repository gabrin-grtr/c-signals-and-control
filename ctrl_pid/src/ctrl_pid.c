/**
 * @file ctrl_pid.c
 * @brief Implementation of N-Dimensional, Framework-Agnostic PID Controller.
 */

#include "ctrl_pid.h"
#include "ctrl_pid_priv.h"
#include <string.h>
#include <stdlib.h>

ctrl_pid_status_t ctrl_pid_init(const ctrl_pid_config_t *config, ctrl_pid_handle_t *ret_pid)
{
    if (config == NULL || ret_pid == NULL || config->dim == 0) {
        return CTRL_PID_ERR_INVALID_ARG;
    }

    if (config->sample_period_s <= 0.0f) {
        return CTRL_PID_ERR_INVALID_ARG;
    }

    struct ctrl_pid_t *dev = (struct ctrl_pid_t *)calloc(1, sizeof(struct ctrl_pid_t));
    if (dev == NULL) {
        return CTRL_PID_ERR_NO_MEM;
    }

    float *buf = config->memory_buffer;
    if (buf == NULL) {
        dev->internal_buffer = (float *)calloc(CTRL_PID_BUFFER_SIZE(config->dim), sizeof(float));
        if (dev->internal_buffer == NULL) {
            free(dev);
            return CTRL_PID_ERR_NO_MEM;
        }
        buf = dev->internal_buffer;
    }

    dev->dim = config->dim;
    dev->sample_period_s = config->sample_period_s;
    dev->inv_sample_period = 1.0f / config->sample_period_s;

    /* Partition buffer into states and per-channel parameters */
    dev->integral_accum   = &buf[0];
    dev->prev_measurement = &buf[config->dim];
    dev->prev_output      = &buf[2 * config->dim];
    dev->kp               = &buf[3 * config->dim];
    dev->ki               = &buf[4 * config->dim];
    dev->kd               = &buf[5 * config->dim];
    dev->out_min          = &buf[6 * config->dim];
    dev->out_max          = &buf[7 * config->dim];

    for (size_t i = 0; i < config->dim; ++i) {
        const float kp = (config->kp_array != NULL) ? config->kp_array[i] : config->kp;
        const float ki = (config->ki_array != NULL) ? config->ki_array[i] : config->ki;
        const float kd = (config->kd_array != NULL) ? config->kd_array[i] : config->kd;
        const float o_min = (config->out_min_array != NULL) ? config->out_min_array[i] : config->out_min;
        const float o_max = (config->out_max_array != NULL) ? config->out_max_array[i] : config->out_max;

        if (o_max <= o_min) {
            if (dev->internal_buffer) free(dev->internal_buffer);
            free(dev);
            return CTRL_PID_ERR_INVALID_ARG;
        }

        dev->kp[i] = kp;
        dev->ki[i] = ki;
        dev->kd[i] = kd;
        dev->out_min[i] = o_min;
        dev->out_max[i] = o_max;
    }

    memset(dev->integral_accum, 0, sizeof(float) * dev->dim);
    memset(dev->prev_measurement, 0, sizeof(float) * dev->dim);
    memset(dev->prev_output, 0, sizeof(float) * dev->dim);
    dev->is_initialized = true;

    *ret_pid = dev;
    return CTRL_PID_OK;
}

ctrl_pid_status_t ctrl_pid_deinit(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return CTRL_PID_ERR_INVALID_ARG;
    }

    if (pid->internal_buffer != NULL) {
        free(pid->internal_buffer);
    }
    pid->is_initialized = false;
    free(pid);
    return CTRL_PID_OK;
}

ctrl_pid_status_t ctrl_pid_reset(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return CTRL_PID_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CTRL_PID_ERR_INVALID_STATE;
    }

    memset(pid->integral_accum, 0, sizeof(float) * pid->dim);
    memset(pid->prev_measurement, 0, sizeof(float) * pid->dim);
    memset(pid->prev_output, 0, sizeof(float) * pid->dim);

    return CTRL_PID_OK;
}

ctrl_pid_status_t ctrl_pid_set_gains(ctrl_pid_handle_t pid, float kp, float ki, float kd)
{
    if (pid == NULL) {
        return CTRL_PID_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CTRL_PID_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < pid->dim; ++i) {
        pid->kp[i] = kp;
        pid->ki[i] = ki;
        pid->kd[i] = kd;
    }

    return CTRL_PID_OK;
}

ctrl_pid_status_t ctrl_pid_set_gains_channel(ctrl_pid_handle_t pid, size_t channel, float kp, float ki, float kd)
{
    if (pid == NULL || channel >= pid->dim) {
        return CTRL_PID_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CTRL_PID_ERR_INVALID_STATE;
    }

    pid->kp[channel] = kp;
    pid->ki[channel] = ki;
    pid->kd[channel] = kd;

    return CTRL_PID_OK;
}

ctrl_pid_status_t ctrl_pid_set_limits(ctrl_pid_handle_t pid, float out_min, float out_max)
{
    if (pid == NULL || out_max <= out_min) {
        return CTRL_PID_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CTRL_PID_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < pid->dim; ++i) {
        pid->out_min[i] = out_min;
        pid->out_max[i] = out_max;
    }

    return CTRL_PID_OK;
}

ctrl_pid_status_t ctrl_pid_set_limits_channel(ctrl_pid_handle_t pid, size_t channel, float out_min, float out_max)
{
    if (pid == NULL || channel >= pid->dim || out_max <= out_min) {
        return CTRL_PID_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CTRL_PID_ERR_INVALID_STATE;
    }

    pid->out_min[channel] = out_min;
    pid->out_max[channel] = out_max;

    return CTRL_PID_OK;
}

ctrl_pid_status_t ctrl_pid_process(ctrl_pid_handle_t pid,
                                   const float *setpoints,
                                   const float *measurements,
                                   const float *feedforwards,
                                   const float *observer_derivatives,
                                   float *out_control_signals)
{
    if (pid == NULL || setpoints == NULL || measurements == NULL || out_control_signals == NULL) {
        return CTRL_PID_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CTRL_PID_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < pid->dim; ++i) {
        const float r = setpoints[i];
        const float y = measurements[i];
        const float e = r - y;

        /* 1. Proportional term */
        const float p_term = pid->kp[i] * e;

        /* 2. Derivative term (derivative on measurement to avoid kick) */
        float d_term = 0.0f;
        if (observer_derivatives != NULL) {
            d_term = -pid->kd[i] * observer_derivatives[i];
        } else {
            const float dy = (y - pid->prev_measurement[i]) * pid->inv_sample_period;
            d_term = -pid->kd[i] * dy;
        }

        /* 3. Feedforward term */
        const float ff_term = (feedforwards != NULL) ? feedforwards[i] : 0.0f;

        /* 4. Tentative unsaturated output */
        const float u_unsat = p_term + pid->integral_accum[i] + d_term + ff_term;

        /* 5. Saturation */
        float u_sat = u_unsat;
        if (u_sat > pid->out_max[i]) {
            u_sat = pid->out_max[i];
        } else if (u_sat < pid->out_min[i]) {
            u_sat = pid->out_min[i];
        }

        /* 6. Anti-windup integration (clamping / back-calculation condition) */
        bool allow_integration = true;
        if (u_unsat > pid->out_max[i] && e > 0.0f) {
            allow_integration = false;
        } else if (u_unsat < pid->out_min[i] && e < 0.0f) {
            allow_integration = false;
        }

        if (allow_integration) {
            pid->integral_accum[i] += pid->ki[i] * e * pid->sample_period_s;
        }

        /* 7. Store outputs and historical states */
        out_control_signals[i] = u_sat;
        pid->prev_output[i] = u_sat;
        pid->prev_measurement[i] = y;
    }

    return CTRL_PID_OK;
}

ctrl_pid_status_t ctrl_pid_process_scalar(ctrl_pid_handle_t pid,
                                          float setpoint,
                                          float measurement,
                                          float feedforward,
                                          const float *observer_derivative,
                                          float *out_control_signal)
{
    if (pid == NULL || pid->dim != 1) {
        return CTRL_PID_ERR_INVALID_ARG;
    }

    return ctrl_pid_process(pid,
                            &setpoint,
                            &measurement,
                            &feedforward,
                            observer_derivative,
                            out_control_signal);
}
