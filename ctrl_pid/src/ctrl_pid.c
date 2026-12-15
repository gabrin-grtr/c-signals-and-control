/**
 * @file ctrl_pid.c
 * @brief N-dimensional PID controller implementation.
 */

#include "ctrl_pid.h"
#include "ctrl_pid_priv.h"
#include "csc_port.h"
#include <string.h>

#if CSC_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static csc_status_t ctrl_pid_setup_instance(struct ctrl_pid_t *dev,
                                            const ctrl_pid_config_t *config,
                                            csc_real_t *buf)
{
    if (!CSC_ISFINITE(config->sample_period_s) || config->sample_period_s <= (csc_real_t)0.0) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!CSC_ISFINITE(config->max_rate_per_s) || !CSC_ISFINITE(config->safe_output)) {
        return CSC_ERR_INVALID_ARG;
    }

    dev->dim = config->dim;
    dev->sample_period_s = config->sample_period_s;
    /* Precompute 1/dt once at init so the hot loop avoids floating-point division. */
    dev->inv_sample_period = (csc_real_t)1.0 / config->sample_period_s;
    dev->max_rate_per_s = config->max_rate_per_s;
    dev->safe_output = config->safe_output;

    /* Partition the single flat caller buffer into contiguous per-channel slices
     * to avoid separate allocations and keep active states cache-local. */
    dev->integral_accum   = &buf[0];
    dev->prev_measurement = &buf[config->dim];
    dev->prev_output      = &buf[2u * config->dim];
    dev->kp               = &buf[3u * config->dim];
    dev->ki               = &buf[4u * config->dim];
    dev->kd               = &buf[5u * config->dim];
    dev->out_min          = &buf[6u * config->dim];
    dev->out_max          = &buf[7u * config->dim];

    const bool scalar_unbounded = (config->out_min_array == NULL &&
                                   config->out_max_array == NULL &&
                                   config->out_min == (csc_real_t)0.0 &&
                                   config->out_max == (csc_real_t)0.0);

    for (size_t i = 0; i < config->dim; ++i) {
        const csc_real_t kp = (config->kp_array != NULL) ? config->kp_array[i] : config->kp;
        const csc_real_t ki = (config->ki_array != NULL) ? config->ki_array[i] : config->ki;
        const csc_real_t kd = (config->kd_array != NULL) ? config->kd_array[i] : config->kd;
        const csc_real_t o_min = scalar_unbounded ? -CSC_REAL_MAX
                                 : ((config->out_min_array != NULL) ? config->out_min_array[i] : config->out_min);
        const csc_real_t o_max = scalar_unbounded ? CSC_REAL_MAX
                                 : ((config->out_max_array != NULL) ? config->out_max_array[i] : config->out_max);

        if (!CSC_ISFINITE(kp) || !CSC_ISFINITE(ki) || !CSC_ISFINITE(kd) ||
            !CSC_ISFINITE(o_min) || !CSC_ISFINITE(o_max) || (o_max <= o_min)) {
            return CSC_ERR_INVALID_ARG;
        }

        dev->kp[i] = kp;
        dev->ki[i] = ki;
        dev->kd[i] = kd;
        dev->out_min[i] = o_min;
        dev->out_max[i] = o_max;
    }

    memset(dev->integral_accum, 0, sizeof(csc_real_t) * dev->dim);
    memset(dev->prev_measurement, 0, sizeof(csc_real_t) * dev->dim);
    memset(dev->prev_output, 0, sizeof(csc_real_t) * dev->dim);

    dev->fault_flags = CSC_FAULT_NONE;
    dev->is_safe_state = false;
    dev->has_prev_output = false;
    dev->is_initialized = true;

    return CSC_OK;
}

csc_status_t ctrl_pid_init(ctrl_pid_storage_t *storage,
                           const ctrl_pid_config_t *config,
                           ctrl_pid_handle_t *ret_pid)
{
    if (storage == NULL || config == NULL || ret_pid == NULL ||
        config->dim == 0u || config->memory_buffer == NULL) {
        return CSC_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    /* Cast through (void *) because storage->_align guarantees alignment for struct ctrl_pid_t. */
    struct ctrl_pid_t *dev = (struct ctrl_pid_t *)(void *)storage->bytes;
    dev->internal_buffer = NULL;
    dev->owns_struct = false;

    const csc_status_t status = ctrl_pid_setup_instance(dev, config, config->memory_buffer);
    if (status != CSC_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_pid = dev;
    return CSC_OK;
}

csc_status_t ctrl_pid_deinit(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    pid->is_initialized = false;
    return CSC_OK;
}

#if CSC_ENABLE_DYNAMIC_ALLOC
csc_status_t ctrl_pid_create(const ctrl_pid_config_t *config, ctrl_pid_handle_t *ret_pid)
{
    if (config == NULL || ret_pid == NULL || config->dim == 0u) {
        return CSC_ERR_INVALID_ARG;
    }

    struct ctrl_pid_t *dev = (struct ctrl_pid_t *)calloc(1u, sizeof(struct ctrl_pid_t));
    if (dev == NULL) {
        return CSC_ERR_NO_MEM;
    }

    csc_real_t *buf = config->memory_buffer;
    if (buf == NULL) {
        dev->internal_buffer = (csc_real_t *)calloc(CTRL_PID_BUFFER_SIZE(config->dim), sizeof(csc_real_t));
        if (dev->internal_buffer == NULL) {
            free(dev);
            return CSC_ERR_NO_MEM;
        }
        buf = dev->internal_buffer;
    }

    dev->owns_struct = true;
    const csc_status_t status = ctrl_pid_setup_instance(dev, config, buf);
    if (status != CSC_OK) {
        if (dev->internal_buffer != NULL) {
            free(dev->internal_buffer);
        }
        free(dev);
        return status;
    }

    *ret_pid = dev;
    return CSC_OK;
}

csc_status_t ctrl_pid_destroy(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->owns_struct) {
        return CSC_ERR_INVALID_STATE;
    }

    if (pid->internal_buffer != NULL) {
        free(pid->internal_buffer);
    }
    pid->is_initialized = false;
    free(pid);
    return CSC_OK;
}
#endif

csc_status_t ctrl_pid_reset(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    memset(pid->integral_accum, 0, sizeof(csc_real_t) * pid->dim);
    memset(pid->prev_measurement, 0, sizeof(csc_real_t) * pid->dim);
    memset(pid->prev_output, 0, sizeof(csc_real_t) * pid->dim);
    pid->fault_flags = CSC_FAULT_NONE;
    pid->is_safe_state = false;
    pid->has_prev_output = false;

    return CSC_OK;
}

csc_status_t ctrl_pid_set_gains(ctrl_pid_handle_t pid, csc_real_t kp, csc_real_t ki, csc_real_t kd)
{
    if (pid == NULL || !CSC_ISFINITE(kp) || !CSC_ISFINITE(ki) || !CSC_ISFINITE(kd)) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < pid->dim; ++i) {
        pid->kp[i] = kp;
        pid->ki[i] = ki;
        pid->kd[i] = kd;
    }

    return CSC_OK;
}

csc_status_t ctrl_pid_set_gains_channel(ctrl_pid_handle_t pid, size_t channel,
                                        csc_real_t kp, csc_real_t ki, csc_real_t kd)
{
    if (pid == NULL || channel >= pid->dim ||
        !CSC_ISFINITE(kp) || !CSC_ISFINITE(ki) || !CSC_ISFINITE(kd)) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    pid->kp[channel] = kp;
    pid->ki[channel] = ki;
    pid->kd[channel] = kd;

    return CSC_OK;
}

csc_status_t ctrl_pid_set_limits(ctrl_pid_handle_t pid, csc_real_t out_min, csc_real_t out_max)
{
    if (pid == NULL || !CSC_ISFINITE(out_min) || !CSC_ISFINITE(out_max) || out_max <= out_min) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < pid->dim; ++i) {
        pid->out_min[i] = out_min;
        pid->out_max[i] = out_max;
    }

    return CSC_OK;
}

csc_status_t ctrl_pid_set_limits_channel(ctrl_pid_handle_t pid, size_t channel,
                                         csc_real_t out_min, csc_real_t out_max)
{
    if (pid == NULL || channel >= pid->dim ||
        !CSC_ISFINITE(out_min) || !CSC_ISFINITE(out_max) || out_max <= out_min) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    pid->out_min[channel] = out_min;
    pid->out_max[channel] = out_max;

    return CSC_OK;
}

csc_status_t ctrl_pid_set_rate_limit(ctrl_pid_handle_t pid, csc_real_t max_rate_per_s)
{
    if (pid == NULL || !CSC_ISFINITE(max_rate_per_s)) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    pid->max_rate_per_s = max_rate_per_s;
    return CSC_OK;
}

csc_status_t ctrl_pid_set_safe_output(ctrl_pid_handle_t pid, csc_real_t safe_output)
{
    if (pid == NULL || !CSC_ISFINITE(safe_output)) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    pid->safe_output = safe_output;
    return CSC_OK;
}

csc_status_t ctrl_pid_enter_safe_state(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    pid->is_safe_state = true;
    pid->fault_flags |= CSC_FAULT_SAFE_STATE;
    memset(pid->integral_accum, 0, sizeof(csc_real_t) * pid->dim);
    csc_port_notify_fault("ctrl_pid", pid->fault_flags);
    return CSC_OK;
}

csc_status_t ctrl_pid_clear_safe_state(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    pid->is_safe_state = false;
    pid->fault_flags &= ~CSC_FAULT_SAFE_STATE;
    return CSC_OK;
}

csc_status_t ctrl_pid_clear_fault_flags(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    pid->fault_flags = pid->is_safe_state ? CSC_FAULT_SAFE_STATE : CSC_FAULT_NONE;
    return CSC_OK;
}

csc_status_t ctrl_pid_get_fault_flags(ctrl_pid_handle_t pid, csc_fault_flags_t *out_flags)
{
    if (pid == NULL || out_flags == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    *out_flags = pid->fault_flags;
    return CSC_OK;
}

csc_status_t ctrl_pid_get_last_output(ctrl_pid_handle_t pid, size_t channel, csc_real_t *out_value)
{
    if (pid == NULL || channel >= pid->dim || out_value == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    *out_value = pid->prev_output[channel];
    return CSC_OK;
}

csc_status_t ctrl_pid_get_integral(ctrl_pid_handle_t pid, size_t channel, csc_real_t *out_value)
{
    if (pid == NULL || channel >= pid->dim || out_value == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    *out_value = pid->integral_accum[channel];
    return CSC_OK;
}

csc_status_t ctrl_pid_is_saturated(ctrl_pid_handle_t pid, size_t channel, bool *out_saturated)
{
    if (pid == NULL || channel >= pid->dim || out_saturated == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    const csc_real_t u = pid->prev_output[channel];
    *out_saturated = (u >= pid->out_max[channel]) || (u <= pid->out_min[channel]);
    return CSC_OK;
}

csc_status_t ctrl_pid_process(ctrl_pid_handle_t pid,
                              const csc_real_t *setpoints,
                              const csc_real_t *measurements,
                              const csc_real_t *feedforwards,
                              const csc_real_t *observer_derivatives,
                              csc_real_t *out_control_signals)
{
    if (pid == NULL || setpoints == NULL || measurements == NULL || out_control_signals == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    if (CSC_UNLIKELY(pid->is_safe_state)) {
        for (size_t i = 0; i < pid->dim; ++i) {
            const csc_real_t safe = CSC_CLAMP(pid->safe_output, pid->out_min[i], pid->out_max[i]);
            out_control_signals[i] = safe;
            pid->prev_output[i] = safe;
        }
        pid->has_prev_output = true;
        return CSC_ERR_FAULT_ACTIVE;
    }

    /* Reject the entire sample if any input is non-finite so state stays intact. */
    for (size_t i = 0; i < pid->dim; ++i) {
        if (!CSC_ISFINITE(setpoints[i]) || !CSC_ISFINITE(measurements[i]) ||
            (feedforwards != NULL && !CSC_ISFINITE(feedforwards[i])) ||
            (observer_derivatives != NULL && !CSC_ISFINITE(observer_derivatives[i]))) {
            pid->fault_flags |= CSC_FAULT_NON_FINITE_INPUT;
            csc_port_notify_fault("ctrl_pid", pid->fault_flags);
            for (size_t j = 0; j < pid->dim; ++j) {
                const csc_real_t safe = CSC_CLAMP(pid->safe_output, pid->out_min[j], pid->out_max[j]);
                out_control_signals[j] = safe;
                pid->prev_output[j] = safe;
            }
            pid->has_prev_output = true;
            return CSC_ERR_NON_FINITE;
        }
    }

    const csc_real_t max_delta = (pid->max_rate_per_s > (csc_real_t)0.0)
                                 ? (pid->max_rate_per_s * pid->sample_period_s)
                                 : (csc_real_t)0.0;

    for (size_t i = 0; i < pid->dim; ++i) {
        const csc_real_t r = setpoints[i];
        const csc_real_t y = measurements[i];
        const csc_real_t e = r - y;

        const csc_real_t p_term = pid->kp[i] * e;

        /* Derivative on measurement avoids derivative kick on setpoint steps. */
        csc_real_t d_term = (csc_real_t)0.0;
        if (observer_derivatives != NULL) {
            d_term = -pid->kd[i] * observer_derivatives[i];
        } else {
            const csc_real_t dy = (y - pid->prev_measurement[i]) * pid->inv_sample_period;
            d_term = -pid->kd[i] * dy;
        }

        const csc_real_t ff_term = (feedforwards != NULL) ? feedforwards[i] : (csc_real_t)0.0;
        const csc_real_t u_unsat = p_term + pid->integral_accum[i] + d_term + ff_term;

        csc_real_t u_sat = u_unsat;
        if (u_sat > pid->out_max[i]) {
            u_sat = pid->out_max[i];
            pid->fault_flags |= CSC_FAULT_SATURATED;
        } else if (u_sat < pid->out_min[i]) {
            u_sat = pid->out_min[i];
            pid->fault_flags |= CSC_FAULT_SATURATED;
        }

        if (max_delta > (csc_real_t)0.0 && pid->has_prev_output) {
            const csc_real_t delta = u_sat - pid->prev_output[i];
            if (delta > max_delta) {
                u_sat = pid->prev_output[i] + max_delta;
                pid->fault_flags |= CSC_FAULT_RATE_LIMITED;
            } else if (delta < -max_delta) {
                u_sat = pid->prev_output[i] - max_delta;
                pid->fault_flags |= CSC_FAULT_RATE_LIMITED;
            }
        }

        /* Pause integration when saturated in the same direction as the error. */
        bool allow_integration = true;
        if (u_unsat > pid->out_max[i] && e > (csc_real_t)0.0) {
            allow_integration = false;
        } else if (u_unsat < pid->out_min[i] && e < (csc_real_t)0.0) {
            allow_integration = false;
        }

        if (allow_integration) {
            pid->integral_accum[i] += pid->ki[i] * e * pid->sample_period_s;
        }

        out_control_signals[i] = u_sat;
        pid->prev_output[i] = u_sat;
        pid->prev_measurement[i] = y;
    }

    pid->has_prev_output = true;
    return CSC_OK;
}

csc_status_t ctrl_pid_process_scalar(ctrl_pid_handle_t pid,
                                     csc_real_t setpoint,
                                     csc_real_t measurement,
                                     csc_real_t feedforward,
                                     const csc_real_t *observer_derivative,
                                     csc_real_t *out_control_signal)
{
    if (pid == NULL || pid->dim != 1u) {
        return CSC_ERR_INVALID_ARG;
    }

    return ctrl_pid_process(pid,
                            &setpoint,
                            &measurement,
                            &feedforward,
                            observer_derivative,
                            out_control_signal);
}
