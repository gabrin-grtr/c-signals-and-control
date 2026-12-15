# Changelog

All notable changes to this project are documented in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.2.0] - 2026-12-15

### Added

* Shared header-only `core/` module (`csc_config.h`, `csc_types.h`, `csc_port.h`) providing unified `csc_status_t`, `csc_real_t`, `csc_fault_flags_t`, `CSC_STATIC_ASSERT`, and optional platform hooks.
* Modular CMake build options (`CSC_BUILD_<MODULE>`, `CSC_ENABLE_DYNAMIC_ALLOC`, `CSC_USE_DOUBLE`, `CSC_STRICT_WARNINGS`, `CSC_ENABLE_SANITIZERS`) and `csc::all` meta-target.
* Quick-start default configuration macros (`*_CONFIG_DEFAULT`, `FILTER_LPF_CONFIG_CUTOFF`, `FILTER_EMA_CONFIG_WINDOW`) and zero-initialized defaults across modules.
* Non-finite input protection (`CSC_ERR_NON_FINITE`, `CSC_FAULT_NON_FINITE_INPUT`) across all six modules without corrupting internal filter or controller state.
* Controller safety and telemetry APIs in `ctrl_pid` and `ctrl_imc`: slew-rate limiting (`max_rate_per_s`), explicit safe-state fallback (`enter_safe_state`, `clear_safe_state`, `safe_output`), and read-only diagnostic getters.
* Fault flag getters (`*_get_fault_flags`, `*_clear_fault_flags`) in `filter_lpf`, `filter_ema`, `filter_abg`, and `att_madgwick`.
* Dual static and dynamic CI matrix with AddressSanitizer and UndefinedBehaviorSanitizer in `.github/workflows/ci.yml`.

### Changed

* **BREAKING:** `<mod>_init()` across all six modules now requires caller-owned `<mod>_storage_t` and `memory_buffer` (where applicable), eliminating dynamic heap allocation in the default build.
* **BREAKING:** Renamed `feedbacks` to `measurements` in `ctrl_imc_process()` and `ctrl_imc_process_scalar()`.
* Moved optional heap allocation to `<mod>_create()` and `<mod>_destroy()`, compiled only when `CSC_ENABLE_DYNAMIC_ALLOC=1`.
* Updated all `README.md` files, `idf_component.yml` manifests, and Unity MCU tests to `0.2.0`.

## [0.1.0] - 2026-12-14

### Added

* Initial C99 release with `filter_lpf`, `filter_ema`, `filter_abg`, `att_madgwick`, `ctrl_pid`, and `ctrl_imc`.
* Host unit tests via CMake/CTest and ESP-IDF component integration.
