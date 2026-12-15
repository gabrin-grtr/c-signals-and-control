/**
 * @file filter_abg_priv.h
 * @brief Private state for filter_abg.
 */

#pragma once

#include "filter_abg.h"

struct filter_abg_t {
    size_t dim;
    csc_real_t sample_period_s;

    csc_real_t dt_half_sq;
    csc_real_t inv_dt;
    csc_real_t inv_half_dt_sq;

    csc_real_t *position;
    csc_real_t *velocity;
    csc_real_t *acceleration;
    csc_real_t *alpha;
    csc_real_t *beta;
    csc_real_t *gamma;

    csc_real_t *internal_buffer;
    csc_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

CSC_STATIC_ASSERT(sizeof(filter_abg_storage_t) >= sizeof(struct filter_abg_t), filter_abg_storage_size);
