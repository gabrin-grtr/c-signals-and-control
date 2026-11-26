/**
 * @file filter_abg_priv.h
 * @brief Internal concrete representation for N-dimensional Alpha-Beta-Gamma filter.
 */

#pragma once

#include "filter_abg.h"

struct filter_abg_t {
    size_t dim;
    float sample_period_s;

    float dt_half_sq;
    float inv_dt;
    float inv_half_dt_sq;

    float *position;
    float *velocity;
    float *acceleration;
    float *alpha;
    float *beta;
    float *gamma;

    float *internal_buffer;
    bool is_initialized;
};

