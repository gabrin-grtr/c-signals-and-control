/**
 * @file csc_config.h
 * @brief Compile-time configuration and platform detection.
 */

#pragma once

#define CSC_VERSION_MAJOR 0
#define CSC_VERSION_MINOR 2
#define CSC_VERSION_PATCH 0

/* Enable optional heap allocation (<mod>_create / <mod>_destroy). */
#ifndef CSC_ENABLE_DYNAMIC_ALLOC
#define CSC_ENABLE_DYNAMIC_ALLOC 0
#endif

/* Floating-point precision: 0 = float, 1 = double. */
#ifndef CSC_USE_DOUBLE
#define CSC_USE_DOUBLE 0
#endif

/* Target platform detection (override via compiler -D flags). */
#if !defined(CSC_PLATFORM_GENERIC_C99) && !defined(CSC_PLATFORM_ESP_IDF) && \
    !defined(CSC_PLATFORM_STM32) && !defined(CSC_PLATFORM_RP2XXX)
    #if defined(ESP_PLATFORM)
        #define CSC_PLATFORM_ESP_IDF 1
    #elif defined(USE_HAL_DRIVER) || defined(STM32F4) || defined(STM32H7) || defined(STM32G4)
        #define CSC_PLATFORM_STM32 1
    #elif defined(PICO_BOARD) || defined(LIB_PICO_STDLIB)
        #define CSC_PLATFORM_RP2XXX 1
    #else
        #define CSC_PLATFORM_GENERIC_C99 1
    #endif
#endif
