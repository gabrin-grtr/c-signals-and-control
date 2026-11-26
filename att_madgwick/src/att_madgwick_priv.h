/**
 * @file att_madgwick_priv.h
 * @brief Internal concrete representation for Madgwick AHRS filter.
 */

#pragma once

#include "att_madgwick.h"

struct att_madgwick_t {
    float sample_period_s;
    float beta;
    att_madgwick_axis_remap_t remap;
    att_madgwick_quaternion_t q;
    bool is_initialized;
};

