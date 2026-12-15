# Exponential Moving Average Filter

Smooths measurement series by giving higher weight to recent samples.

## Features

* Accepts configuration by direct alpha factor or equivalent sample window length.
* Supports scalar and multi-channel vector processing.
* Allows setting the initial state via `filter_ema_set_state()` and rejects non-finite inputs.

## Specifications

* Header: `include/filter_ema.h`
* Standard: C99
* Data type: `csc_real_t` (`FILTER_EMA_BUFFER_SIZE(dim)` elements)
* Ranges & formula: `alpha` in `(0.0, 1.0]`; window mode `N >= 1` (`alpha = 2 / (N + 1)`)
* Mandatory fields: `dim` (`> 0`), `memory_buffer` (for `filter_ema_init`), plus `alpha` (alpha mode) or `window_samples` (window mode)
* Defaults when zero-initialized: `mode = FILTER_EMA_INIT_ALPHA`

## Quick Start

### Scalar Example

```c
#include "filter_ema.h"

static filter_ema_storage_t ema_storage;
static csc_real_t ema_buffer[FILTER_EMA_BUFFER_SIZE(1)];

filter_ema_config_t cfg = FILTER_EMA_CONFIG_DEFAULT(1, 0.2f, ema_buffer);
filter_ema_handle_t ema = NULL;
filter_ema_init(&ema_storage, &cfg, &ema);

csc_real_t y = 0.0f;
filter_ema_process_scalar(ema, 12.4f, &y);
```

### Multi-Channel Example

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

## Building and Testing

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

### Integration in Specific Environments

* **ESP-IDF:** Add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `filter_ema` in your `components/` directory.
