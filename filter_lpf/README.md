# First-Order Low-Pass Filter

Attenuates high-frequency noise in numeric signals using a discrete first-order filter.

## Features

* Supports configuration by cutoff frequency in hertz or direct smoothing factor.
* Processes single or multiple channels in parallel with independent per-channel frequencies.
* Allows preloading the internal state to avoid startup transients.

## Specifications

* Header: `include/filter_lpf.h`
* Standard: C99
* Data type: `float` (`FILTER_LPF_BUFFER_SIZE(dim)` elements)
* Units & ranges: `alpha` in `(0.0, 1.0]`, `cutoff_freq_hz` (`[Hz]`, `-3 dB`), `sample_period_s` (`[s]`, `> 0`)

## Quick Start

### Scalar Example

```c
#include "filter_lpf.h"

filter_lpf_config_t cfg = {
    .dim = 1,
    .mode = FILTER_LPF_INIT_CUTOFF,
    .cutoff_freq_hz = 10.0f,
    .sample_period_s = 0.01f,
};
filter_lpf_handle_t lpf = NULL;
filter_lpf_init(&cfg, &lpf);

float y = 0.0f;
filter_lpf_process_scalar(lpf, 3.14f, &y);
```

### Multi-Channel Example

```c
const float fc[3] = { 5.0f, 10.0f, 15.0f };
filter_lpf_config_t cfg_3d = {
    .dim = 3,
    .mode = FILTER_LPF_INIT_CUTOFF,
    .cutoff_freq_hz_array = fc,
    .sample_period_s = 0.01f,
};
filter_lpf_handle_t lpf_3d = NULL;
filter_lpf_init(&cfg_3d, &lpf_3d);

const float in[3] = { 1.0f, 2.0f, 3.0f };
float out[3] = {0};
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

* **ESP-IDF:** Add the module path to `EXTRA_COMPONENT_DIRS` or place it inside your project's `components/` directory.
