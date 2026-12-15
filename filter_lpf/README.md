# First-Order Low-Pass Filter

Smooths noisy sensor readings by attenuating rapid high-frequency fluctuations while preserving slower underlying trends.

Use `filter_lpf` when you want to specify a physical $-3\text{ dB}$ cutoff frequency in Hertz alongside your sampling period. If you prefer thinking in terms of sample window length, consider [`filter_ema`](../filter_ema/README.md).

## Mathematical Model

Each channel applies a discrete first-order IIR recurrence:

$$
y[k] = \alpha \, u[k] + (1 - \alpha) \, y[k-1]
$$

When initialized in cutoff mode (`FILTER_LPF_INIT_CUTOFF`), $\alpha$ is derived from the continuous transfer function $H(s) = \frac{\omega_c}{s + \omega_c}$ via Backward-Euler discretization:

$$
\alpha = \frac{2 \pi f_c \, \Delta t}{1 + 2 \pi f_c \, \Delta t}
$$

## Initialization Modes & Runtime Behavior

* **Direct mode (`FILTER_LPF_INIT_DIRECT`):** configure smoothing directly with $\alpha \in (0, 1]$, where $\alpha = 1$ passes the input unchanged.
* **Cutoff mode (`FILTER_LPF_INIT_CUTOFF`):** configure with physical cutoff frequency $f_c$ (`[Hz]`) and sampling period $\Delta t$ (`[s]`).
* **State preloading:** call `filter_lpf_set_state()` after initialization to seed `y[-1]` with the first sensor reading and avoid startup transients from zero.
* **Non-finite protection:** if any input sample is `NaN` or `Inf`, `filter_lpf_process()` sets `CSC_FAULT_NON_FINITE_INPUT` and returns `CSC_ERR_NON_FINITE` without altering internal state.

## Specifications & Configuration

| Property | Details |
| :--- | :--- |
| Header | `include/filter_lpf.h` |
| Standard | C99 (`core/include/csc_types.h`) |
| Numeric type | `csc_real_t` (`float` by default, `double` if `CSC_USE_DOUBLE=ON`) |
| State buffer | `FILTER_LPF_BUFFER_SIZE(dim)` elements of `csc_real_t` |
| Static storage | `filter_lpf_storage_t` (caller-owned, zero heap by default) |

### Parameters, Units, and Domains

| Field | Unit | Valid Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `dim` | — | `> 0` | Mandatory |
| `mode` | — | `FILTER_LPF_INIT_DIRECT` or `CUTOFF` | `FILTER_LPF_INIT_DIRECT` |
| `memory_buffer` | — | Size `FILTER_LPF_BUFFER_SIZE(dim)` | Mandatory for `init` |
| `alpha` / `alpha_array` | — | `(0.0, 1.0]` | Mandatory in `DIRECT` |
| `cutoff_freq_hz` / `cutoff_freq_hz_array` ($f_c$) | $\text{Hz}$ | `> 0` | Mandatory in `CUTOFF` |
| `sample_period_s` ($\Delta t$) | $\text{s}$ | `> 0` | Mandatory in `CUTOFF` |

## Core API Reference

### Lifecycle

* `filter_lpf_init(storage, config, &filter)` — initializes the filter in caller-owned `filter_lpf_storage_t` and `config->memory_buffer`.
* `filter_lpf_deinit(filter)` — marks a statically initialized filter as uninitialized.
* `filter_lpf_create(config, &filter)` / `filter_lpf_destroy(filter)` — optional heap-allocated lifecycle when `CSC_ENABLE_DYNAMIC_ALLOC=1`.
* `filter_lpf_reset(filter)` — zeros all channel states and clears active fault flags.

### Execution & State

* `filter_lpf_process(filter, input, out_filtered)` — filters all `dim` channels. `out_filtered` may be `NULL` to update internal state only.
* `filter_lpf_process_scalar(filter, input, &out_filtered)` — single-channel convenience wrapper (requires `dim == 1`).
* `filter_lpf_set_state(filter, initial_values)` — preloads `y[k-1]` across all channels (rejects non-finite values).
* `filter_lpf_get_output(filter, out_values)` — copies current filtered state without advancing a sample.
* `filter_lpf_get_fault_flags(filter, &flags)` / `filter_lpf_clear_fault_flags(filter)` — reads or clears sticky `csc_fault_flags_t`.

## Quick Start

### Scalar Example

Initialize a 1D low-pass filter with a $10\text{ Hz}$ cutoff at $100\text{ Hz}$ sampling ($\Delta t = 0.01\text{ s}$) using `FILTER_LPF_CONFIG_CUTOFF`:

```c
#include "filter_lpf.h"

static filter_lpf_storage_t lpf_storage;
static csc_real_t lpf_buffer[FILTER_LPF_BUFFER_SIZE(1)];

filter_lpf_config_t cfg = FILTER_LPF_CONFIG_CUTOFF(1, 10.0f, 0.01f, lpf_buffer);
filter_lpf_handle_t lpf = NULL;

if (filter_lpf_init(&lpf_storage, &cfg, &lpf) == CSC_OK) {
    csc_real_t y = 0.0f;
    filter_lpf_process_scalar(lpf, 3.14f, &y);
    filter_lpf_deinit(lpf);
}
```

### Multi-Channel Example

Assign distinct $-3\text{ dB}$ cutoff frequencies per channel with `cutoff_freq_hz_array`:

```c
static filter_lpf_storage_t lpf_3d_storage;
static csc_real_t lpf_3d_buffer[FILTER_LPF_BUFFER_SIZE(3)];

const csc_real_t fc[3] = { 5.0f, 10.0f, 15.0f };
filter_lpf_config_t cfg_3d = {
    .dim = 3,
    .mode = FILTER_LPF_INIT_CUTOFF,
    .cutoff_freq_hz_array = fc,
    .sample_period_s = 0.01f,
    .memory_buffer = lpf_3d_buffer,
};

filter_lpf_handle_t lpf_3d = NULL;
filter_lpf_init(&lpf_3d_storage, &cfg_3d, &lpf_3d);

const csc_real_t in[3] = { 1.0f, 2.0f, 3.0f };
csc_real_t out[3] = {0};
filter_lpf_process(lpf_3d, in, out);
```

## Building, Testing & Integration

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

* **CMake:** link `csc::filter_lpf` for this module alone, or `csc::all` for the full collection.
* **ESP-IDF:** add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `filter_lpf` inside `components/`.
* **Bare-metal (STM32, RP2xxx):** add `core/include/`, `filter_lpf/include/`, and `filter_lpf/src/filter_lpf.c` to your build.
