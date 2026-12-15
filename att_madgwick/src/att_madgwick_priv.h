/**
 * @file att_madgwick_priv.h
 * @brief Private state for att_madgwick.
 */

#pragma once

#include "att_madgwick.h"

struct att_madgwick_t {
    float sample_period_s;
    float beta;
    att_madgwick_axis_remap_t remap;
    att_madgwick_quaternion_t q;
    csc_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

CSC_STATIC_ASSERT(sizeof(att_madgwick_storage_t) >= sizeof(struct att_madgwick_t), att_madgwick_storage_size);
