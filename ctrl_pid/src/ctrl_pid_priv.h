/**
 * @file ctrl_pid_priv.h
 * @brief Private state structure for ctrl_pid.
 */

#pragma once

#include "ctrl_pid.h"

struct ctrl_pid_t {
    size_t dim;
    csc_real_t sample_period_s;
    csc_real_t inv_sample_period;
    csc_real_t max_rate_per_s;
    csc_real_t safe_output;

    csc_real_t *internal_buffer;
    csc_real_t *integral_accum;
    csc_real_t *prev_measurement;
    csc_real_t *prev_output;
    csc_real_t *kp;
    csc_real_t *ki;
    csc_real_t *kd;
    csc_real_t *out_min;
    csc_real_t *out_max;

    csc_fault_flags_t fault_flags;
    bool is_initialized;
    bool is_safe_state;
    bool has_prev_output;
    bool owns_struct;
};

CSC_STATIC_ASSERT(sizeof(ctrl_pid_storage_t) >= sizeof(struct ctrl_pid_t), ctrl_pid_storage_size);
