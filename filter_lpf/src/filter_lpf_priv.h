/**
 * @file filter_lpf_priv.h
 * @brief Internal concrete representation for N-dimensional low-pass filter.
 */

#pragma once

#include "filter_lpf.h"

struct filter_lpf_t {
    size_t dim;
    float *alpha;
    float *prev_output;
    float *internal_buffer;
    bool is_initialized;
};

