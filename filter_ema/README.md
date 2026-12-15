# Exponential Moving Average Filter

Computes a running weighted average that reacts faster to recent sensor readings than to older ones, using fixed memory independent of window length.

Use `filter_ema` when you want to smooth telemetry or ADC readings by specifying either a smoothing factor $\alpha$ or an equivalent sample window $N$. If you prefer configuring a frequency cutoff in Hertz, use [`filter_lpf`](../filter_lpf/README.md).

## Mathematical Model

Each channel maintains an exponential moving average $S[k]$:

$$
S[k] = \alpha \, Y[k] + (1 - \alpha) \, S[k-1]
$$

When initialized in window mode (`FILTER_EMA_INIT_WINDOW`), $\alpha$ is derived from the standard $N$-sample center-of-mass equivalence:

$$
\alpha = \frac{2}{N + 1}, \qquad N \ge 1
$$

## Initialization Modes & Runtime Behavior

* **Alpha mode (`FILTER_EMA_INIT_ALPHA`):** set $\alpha \in (0, 1]$ directly; smaller $\alpha$ produces heavier smoothing.
* **Window mode (`FILTER_EMA_INIT_WINDOW`):** set `window_samples` ($N \ge 1$) to match the lag of an $N$-point simple moving average without storing $N$ historical samples.
* **State preloading:** call `filter_ema_set_state()` to initialize $S[-1]$ to the first measurement and avoid a zero-start ramp.
* **Non-finite protection:** rejects `NaN`/`Inf` inputs with `CSC_ERR_NON_FINITE` and sets `CSC_FAULT_NON_FINITE_INPUT` without corrupting $S[k-1]$.

## Specifications & Configuration

| Property | Details |
| :--- | :--- |
| Header | `include/filter_ema.h` |
| Standard | C99 (`core/include/csc_types.h`) |
| Numeric type | `csc_real_t` (`float` by default, `double` if `CSC_USE_DOUBLE=ON`) |
| State buffer | `FILTER_EMA_BUFFER_SIZE(dim)` elements of `csc_real_t` |
| Static storage | `filter_ema_storage_t` (caller-owned, zero heap by default) |

### Parameters and Domains

| Field | Unit | Valid Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `dim` | — | `> 0` | Mandatory |
| `mode` | — | `FILTER_EMA_INIT_ALPHA` or `WINDOW` | `FILTER_EMA_INIT_ALPHA` |
| `memory_buffer` | — | Size `FILTER_EMA_BUFFER_SIZE(dim)` | Mandatory for `init` |
| `alpha` / `alpha_array` | — | `(0.0, 1.0]` | Mandatory in `ALPHA` |
| `window_samples` / `window_samples_array` ($N$) | samples | Integer `>= 1` | Mandatory in `WINDOW` |

## Core API Reference

### Lifecycle

* `filter_ema_init(storage, config, &filter)` — initializes the filter in caller-owned `filter_ema_storage_t` and `config->memory_buffer`.
* `filter_ema_deinit(filter)` — marks a statically initialized filter as uninitialized.
* `filter_ema_create(config, &filter)` / `filter_ema_destroy(filter)` — optional heap-allocated lifecycle when `CSC_ENABLE_DYNAMIC_ALLOC=1`.
* `filter_ema_reset(filter)` — zeros all EMA accumulators and clears active fault flags.

### Execution & State

* `filter_ema_process(filter, samples, out_averages)` — processes all `dim` channels. `out_averages` may be `NULL` to update internal state only.
* `filter_ema_process_scalar(filter, sample, &out_average)` — single-channel convenience wrapper (requires `dim == 1`).
* `filter_ema_set_state(filter, initial_values)` — seeds $S[k-1]$ across all channels.
* `filter_ema_get_average(filter, out_averages)` — reads current EMA values without advancing a sample.
* `filter_ema_get_fault_flags(filter, &flags)` / `filter_ema_clear_fault_flags(filter)` — reads or clears sticky `csc_fault_flags_t`.

## Quick Start

### Scalar Example

Initialize a 1D EMA filter with $\alpha = 0.2$ using `FILTER_EMA_CONFIG_DEFAULT` and process one sample:

```c
#include "filter_ema.h"

static filter_ema_storage_t ema_storage;
static csc_real_t ema_buffer[FILTER_EMA_BUFFER_SIZE(1)];

filter_ema_config_t cfg = FILTER_EMA_CONFIG_DEFAULT(1, 0.2f, ema_buffer);
filter_ema_handle_t ema = NULL;

if (filter_ema_init(&ema_storage, &cfg, &ema) == CSC_OK) {
    csc_real_t y = 0.0f;
    filter_ema_process_scalar(ema, 12.4f, &y);
    filter_ema_deinit(ema);
}
```

### Multi-Channel Example

Filter three channels simultaneously with per-channel smoothing factors:

```c
static filter_ema_storage_t ema_3d_storage;
static csc_real_t ema_3d_buffer[FILTER_EMA_BUFFER_SIZE(3)];

const csc_real_t alphas[3] = { 0.1f, 0.2f, 0.5f };
filter_ema_config_t cfg_3d = {
    .dim = 3,
    .mode = FILTER_EMA_INIT_ALPHA,
    .alpha_array = alphas,
    .memory_buffer = ema_3d_buffer,
};

filter_ema_handle_t ema_3d = NULL;
filter_ema_init(&ema_3d_storage, &cfg_3d, &ema_3d);

const csc_real_t in[3] = { 10.0f, 20.0f, 30.0f };
csc_real_t out[3] = {0};
filter_ema_process(ema_3d, in, out);
```

## Building, Testing & Integration

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

* **CMake:** link `csc::filter_ema` for this module alone, or `csc::all` for the full collection.
* **ESP-IDF:** add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `filter_ema` inside `components/`.
* **Bare-metal (STM32, RP2xxx):** add `core/include/`, `filter_ema/include/`, and `filter_ema/src/filter_ema.c` to your build.
