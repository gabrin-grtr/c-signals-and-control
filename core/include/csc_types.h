/**
 * @file csc_types.h
 * @brief Shared status codes, numeric types, fault flags, and C99 safety macros.
 */

#pragma once

#include "csc_config.h"
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <float.h>

#ifdef __cplusplus
extern "C" {
#endif

#if CSC_USE_DOUBLE
typedef double csc_real_t;
#define CSC_REAL_EPSILON DBL_EPSILON
#define CSC_REAL_MAX     DBL_MAX
#define CSC_SQRT(x)      sqrt(x)
#define CSC_FABS(x)      fabs(x)
#define CSC_FMIN(a, b)   fmin((a), (b))
#define CSC_FMAX(a, b)   fmax((a), (b))
#else
typedef float csc_real_t;
#define CSC_REAL_EPSILON FLT_EPSILON
#define CSC_REAL_MAX     FLT_MAX
#define CSC_SQRT(x)      sqrtf(x)
#define CSC_FABS(x)      fabsf(x)
#define CSC_FMIN(a, b)   fminf((a), (b))
#define CSC_FMAX(a, b)   fmaxf((a), (b))
#endif

#define CSC_ISFINITE(x) isfinite(x)
#define CSC_CLAMP(x, lo, hi) (((x) < (lo)) ? (lo) : (((x) > (hi)) ? (hi) : (x)))

/**
 * @brief Portable compile-time assertion compatible with strict C99 (-Wpedantic).
 */
#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
#define CSC_STATIC_ASSERT(cond, name) _Static_assert((cond), #name)
#else
#define CSC_STATIC_ASSERT(cond, name) typedef char csc_static_assert_##name[(cond) ? 1 : -1]
#endif

/**
 * @brief Unified status return codes across all CSC modules.
 */
typedef enum {
    CSC_OK = 0,
    CSC_ERR_INVALID_ARG = -1,
    CSC_ERR_INVALID_STATE = -2,
    CSC_ERR_NO_MEM = -3,
    CSC_ERR_NON_FINITE = -4,
    CSC_ERR_FAULT_ACTIVE = -5,
    CSC_ERR_NOT_SUPPORTED = -6
} csc_status_t;

/**
 * @brief Bitmask flags for runtime safety and operational telemetry.
 */
typedef uint32_t csc_fault_flags_t;

#define CSC_FAULT_NONE             ((csc_fault_flags_t)0u)
#define CSC_FAULT_NON_FINITE_INPUT ((csc_fault_flags_t)(1u << 0))
#define CSC_FAULT_SATURATED        ((csc_fault_flags_t)(1u << 1))
#define CSC_FAULT_RATE_LIMITED     ((csc_fault_flags_t)(1u << 2))
#define CSC_FAULT_SAFE_STATE       ((csc_fault_flags_t)(1u << 3))
#define CSC_FAULT_STALE_SAMPLE     ((csc_fault_flags_t)(1u << 4))

#ifdef __cplusplus
}
#endif
