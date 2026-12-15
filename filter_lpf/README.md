# First-Order Low-Pass Filter

Attenuates high-frequency noise in numeric signals using a discrete first-order filter.

## Features

* Supports configuration by cutoff frequency in hertz or direct smoothing factor.
* Processes single or multiple channels in parallel with independent per-channel frequencies.
* Allows setting the initial state to avoid startup transients and rejects non-finite inputs.

## Specifications

* Header: `include/filter_lpf.h`
* Standard: C99
* Data type: `csc_real_t` (`FILTER_LPF_BUFFER_SIZE(dim)` elements)
* Units & ranges: `alpha` in `(0.0, 1.0]`, `cutoff_freq_hz` (`[Hz]`, `-3 dB`), `sample_period_s` (`[s]`, `> 0`)
* Mandatory fields: `dim` (`> 0`), `memory_buffer` (for `filter_lpf_init`), plus `alpha` (direct mode) or `cutoff_freq_hz` and `sample_period_s` (cutoff mode)
* Defaults when zero-initialized: `mode = FILTER_LPF_INIT_DIRECT`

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
