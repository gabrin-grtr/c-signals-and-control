/**
 * @file filter_ema_priv.h
 * @brief Internal concrete representation for N-dimensional EMA filter.
 */

#pragma once

#include "filter_ema.h"

struct filter_ema_t {
    size_t dim;
    float *alpha;
    float *average;
    float *internal_buffer;
    bool is_initialized;
};

