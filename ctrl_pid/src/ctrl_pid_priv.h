/**
 * @file ctrl_pid_priv.h
 * @brief Internal concrete structure definition for N-dimensional PID controller.
 */

#pragma once

#include "ctrl_pid.h"

struct ctrl_pid_t {
    size_t dim;
    float sample_period_s;
    float inv_sample_period;

    float *internal_buffer; /* Dynamically allocated if config->memory_buffer == NULL */
    float *integral_accum;
    float *prev_measurement;
    float *prev_output;
    float *kp;
    float *ki;
    float *kd;
    float *out_min;
    float *out_max;

    bool is_initialized;
};

