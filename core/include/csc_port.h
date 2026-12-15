/**
 * @file csc_port.h
 * @brief Optional, non-invasive hardware and runtime hooks.
 *
 * Defaults to pure C99 no-ops. Target-specific ports (ESP-IDF, STM32, RP2xxx)
 * can override weak hooks or macros without modifying core algorithm sources.
 */

#pragma once

#include "csc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__GNUC__) || defined(__clang__)
#define CSC_WEAK __attribute__((weak))
#define CSC_LIKELY(x)   __builtin_expect(!!(x), 1)
#define CSC_UNLIKELY(x) __builtin_expect(!!(x), 0)
#else
#define CSC_WEAK
#define CSC_LIKELY(x)   (x)
#define CSC_UNLIKELY(x) (x)
#endif

/**
 * @brief Optional hook invoked when a module enters a fault or safe state.
 *
 * Default implementation is a no-op. Applications or MCU ports may override
 * this symbol to toggle a fault GPIO, log diagnostics, or trigger a safe stop.
 *
 * @param[in] module_tag Short identifier of the reporting module (e.g. "ctrl_pid").
 * @param[in] flags      Active fault bitmask.
 */
static inline void csc_port_notify_fault(const char *module_tag, csc_fault_flags_t flags)
{
    (void)module_tag;
    (void)flags;
}

/**
 * @brief Optional microsecond timestamp hook for future timing/jitter telemetry.
 *
 * @return uint64_t Timestamp in microseconds (0 in generic C99 default).
 */
static inline uint64_t csc_port_timestamp_us(void)
{
    return 0ULL;
}

#ifdef __cplusplus
}
#endif
