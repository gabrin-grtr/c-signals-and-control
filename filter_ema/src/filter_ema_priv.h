/**
 * @file filter_ema_priv.h
 * @brief Private state for filter_ema.
 */

#pragma once

#include "filter_ema.h"

struct filter_ema_t {
    size_t dim;
    csc_real_t *alpha;
    csc_real_t *average;
    csc_real_t *internal_buffer;
    csc_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

CSC_STATIC_ASSERT(sizeof(filter_ema_storage_t) >= sizeof(struct filter_ema_t), filter_ema_storage_size);
