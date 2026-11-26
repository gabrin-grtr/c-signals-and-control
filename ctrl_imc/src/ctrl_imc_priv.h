/**
 * @file ctrl_imc_priv.h
 * @brief Internal concrete structure definition for N-dimensional first-order IMC controller.
 */

#pragma once

#include "ctrl_imc.h"

struct ctrl_imc_t {
    size_t dim;
    float *internal_buffer;
    float *prev_output;
    float *prev_error;
    float *k1;
    float *k2;
    float *out_min;
    float *out_max;
    bool is_initialized;
};

