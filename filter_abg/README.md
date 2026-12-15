# Alpha-Beta-Gamma Tracking Filter

Estimates smooth position, velocity, and acceleration from noisy position measurements alone, without matrix inversions or covariance storage.

## Features

* Computes `position`, `velocity`, and `acceleration` simultaneously using a kinematic prediction-correction loop.
* Supports explicit gains (`alpha`, `beta`, `gamma`) or automatic Kalata steady-state gains from `maneuverability` and `measurement_noise`.
* Supports scalar and multi-dimensional operation and rejects non-finite inputs.

## Specifications

* Header: `include/filter_abg.h`
* Standard: C99
* Data type: `csc_real_t` (`FILTER_ABG_BUFFER_SIZE(dim)` elements)
* Variables, units & domains: `sample_period_s` (`dt`) in `[s]` (`> 0`); outputs `position` (`[unit]`), `velocity` (`[unit/s]`), `acceleration` (`[unit/s^2]`); direct gains `alpha` in `(0, 1)`, `beta > 0`, `gamma > 0` with `2*alpha + beta + 0.5*gamma < 4`; statistical mode `maneuverability > 0`, `measurement_noise > 0`
* Mandatory fields: `dim` (`> 0`), `sample_period_s`, `memory_buffer` (for `filter_abg_init`), plus `direct` gains or `statistical` parameters
* Defaults when zero-initialized: `mode = FILTER_ABG_INIT_DIRECT`

## Quick Start

### Scalar Example

```c
#include "filter_abg.h"

static filter_abg_storage_t abg_storage;
static csc_real_t abg_buffer[FILTER_ABG_BUFFER_SIZE(1)];

filter_abg_config_t cfg = FILTER_ABG_CONFIG_DEFAULT(1, 0.01f, 0.4f, 0.1f, 0.01f, abg_buffer);
filter_abg_handle_t abg = NULL;
filter_abg_init(&abg_storage, &cfg, &abg);

filter_abg_output_scalar_t out = {0};
filter_abg_process_scalar(abg, 1.25f, &out);
```

### Multi-Channel Example

```c
static filter_abg_storage_t abg_2d_storage;
static csc_real_t abg_2d_buffer[FILTER_ABG_BUFFER_SIZE(2)];

filter_abg_config_t cfg_2d = FILTER_ABG_CONFIG_DEFAULT(2, 0.01f, 0.4f, 0.1f, 0.01f, abg_2d_buffer);
filter_abg_handle_t abg_2d = NULL;
filter_abg_init(&abg_2d_storage, &cfg_2d, &abg_2d);

const csc_real_t pos_in[2] = { 1.2f, -0.5f };
csc_real_t pos[2] = {0}, vel[2] = {0}, acc[2] = {0};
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

* **ESP-IDF:** Add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `filter_abg` in your `components/` directory.
