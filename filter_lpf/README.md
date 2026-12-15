# First-Order Low-Pass Filter

Smooths noisy sensor readings by attenuating rapid high-frequency fluctuations while preserving slower underlying trends.

## Features

* Supports direct smoothing factor `alpha` or `-3 dB` cutoff frequency configuration.
* Processes single or multiple channels with independent per-channel frequencies and rejects non-finite inputs.

## Specifications

* **Header & Standard:** `include/filter_lpf.h` (C99)
* **Data Type & Buffer:** `csc_real_t` (`FILTER_LPF_BUFFER_SIZE(dim)` elements)

### Filter Equations

```text
y[k]  = alpha * u[k] + (1 - alpha) * y[k-1]
alpha = (2 * pi * fc * dt) / (1 + 2 * pi * fc * dt)   (cutoff mode)
```

### Parameters, Units, and Domains

| Symbol / Field | Unit | Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `dim` | — | `> 0` | Mandatory |
| `mode` | — | `DIRECT` or `CUTOFF` | `FILTER_LPF_INIT_DIRECT` |
| `memory_buffer` | — | Size `FILTER_LPF_BUFFER_SIZE(dim)` | Mandatory for `init` |
| `alpha` | — | `(0.0, 1.0]` | Mandatory in `DIRECT` |
| `cutoff_freq_hz` (`fc`) | `Hz` | `> 0` | Mandatory in `CUTOFF` |
| `sample_period_s` (`dt`) | `s` | `> 0` | Mandatory in `CUTOFF` |

## Quick Start

### Scalar Example

```c
#include "filter_lpf.h"

static filter_lpf_storage_t lpf_storage;
static csc_real_t lpf_buffer[FILTER_LPF_BUFFER_SIZE(1)];

filter_lpf_config_t cfg = FILTER_LPF_CONFIG_CUTOFF(1, 10.0f, 0.01f, lpf_buffer);
filter_lpf_handle_t lpf = NULL;
filter_lpf_init(&lpf_storage, &cfg, &lpf);

csc_real_t y = 0.0f;
filter_lpf_process_scalar(lpf, 3.14f, &y);
```

### Multi-Channel Example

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

## Building and Testing

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

### Integration in Specific Environments

* **ESP-IDF:** Add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `filter_lpf` in your `components/` directory.
