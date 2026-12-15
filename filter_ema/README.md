# Exponential Moving Average Filter

Smooths measurement series by giving higher weight to recent samples.

## Features

* Accepts configuration by direct alpha factor or equivalent sample window length.
* Supports scalar and multi-channel vector processing.
* Allows preloading the initial state via `filter_ema_set_state()`.

## Specifications

* Header: `include/filter_ema.h`
* Standard: C99
* Data type: `float` (`FILTER_EMA_BUFFER_SIZE(dim)` elements)
* Ranges & formula: `alpha` in `(0.0, 1.0]`; window mode `N >= 1` (`alpha = 2 / (N + 1)`)

## Quick Start

### Scalar Example

```c
#include "filter_ema.h"

filter_ema_config_t cfg = {
    .dim = 1,
    .mode = FILTER_EMA_INIT_ALPHA,
    .alpha = 0.2f,
};
filter_ema_handle_t ema = NULL;
filter_ema_init(&cfg, &ema);

float y = 0.0f;
filter_ema_process_scalar(ema, 12.4f, &y);
```

### Multi-Channel Example

```c
const float alphas[3] = { 0.1f, 0.2f, 0.5f };
filter_ema_config_t cfg_3d = {
    .dim = 3,
    .mode = FILTER_EMA_INIT_ALPHA,
    .alpha_array = alphas,
};
filter_ema_handle_t ema_3d = NULL;
filter_ema_init(&cfg_3d, &ema_3d);

const float in[3] = { 10.0f, 20.0f, 30.0f };
float out[3] = {0};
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

* **ESP-IDF:** Add the module path to `EXTRA_COMPONENT_DIRS` or place it inside your project's `components/` directory.
