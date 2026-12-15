/**
 * @file ctrl_imc_priv.h
 * @brief Private state for ctrl_imc.
 */

#pragma once

#include "ctrl_imc.h"

struct ctrl_imc_t {
    size_t dim;
    csc_real_t sample_period_s;
    csc_real_t max_rate_per_s;
    csc_real_t safe_output;

    csc_real_t *internal_buffer;
    csc_real_t *prev_output;
    csc_real_t *prev_error;
    csc_real_t *k1;
    csc_real_t *k2;
    csc_real_t *out_min;
    csc_real_t *out_max;

    csc_fault_flags_t fault_flags;
    bool is_initialized;
    bool is_safe_state;
    bool has_prev_output;
    bool owns_struct;
};

CSC_STATIC_ASSERT(sizeof(ctrl_imc_storage_t) >= sizeof(struct ctrl_imc_t), ctrl_imc_storage_size);
