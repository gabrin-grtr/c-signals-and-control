# Alpha-Beta-Gamma Tracking Filter

Estimates filtered position, velocity, and acceleration from noisy position measurements.

## Features

* Computes position, velocity, and acceleration simultaneously without covariance matrices.
* Supports initialization with explicit gains or statistical maneuverability and noise parameters.
* Supports scalar and multi-dimensional operation.

## Specifications

* Header: `include/filter_abg.h`
* Standard: C99
* Data type: `float` (`FILTER_ABG_BUFFER_SIZE(dim)` elements)
* Units & output: `sample_period_s` (`[s]`, `> 0`); outputs `position` (`[unit]`), `velocity` (`[unit/s]`), `acceleration` (`[unit/s^2]`) in `filter_abg_output_t` or `filter_abg_output_scalar_t`

## Quick Start

### Scalar Example

```c
#include "filter_abg.h"

filter_abg_config_t cfg = {
    .dim = 1,
    .mode = FILTER_ABG_INIT_DIRECT,
    .sample_period_s = 0.01f,
    .direct = { .alpha = 0.4f, .beta = 0.1f, .gamma = 0.01f },
};
filter_abg_handle_t abg = NULL;
filter_abg_init(&cfg, &abg);

filter_abg_output_scalar_t out = {0};
filter_abg_process_scalar(abg, 1.25f, &out);
```

### Multi-Channel Example

```c
filter_abg_config_t cfg_2d = {
    .dim = 2,
    .mode = FILTER_ABG_INIT_DIRECT,
    .sample_period_s = 0.01f,
    .direct = { .alpha = 0.4f, .beta = 0.1f, .gamma = 0.01f },
};
filter_abg_handle_t abg_2d = NULL;
filter_abg_init(&cfg_2d, &abg_2d);

const float pos_in[2] = { 1.2f, -0.5f };
float pos[2] = {0}, vel[2] = {0}, acc[2] = {0};
filter_abg_output_t out_2d = { .position = pos, .velocity = vel, .acceleration = acc };
filter_abg_process(abg_2d, pos_in, &out_2d);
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
