# Alpha-Beta-Gamma Tracking Filter

Estimates smooth position, velocity, and acceleration from noisy position measurements alone, without matrix inversions or covariance storage.

## Features

* Computes `position`, `velocity`, and `acceleration` simultaneously using a kinematic prediction-correction loop.
* Supports explicit gains (`alpha`, `beta`, `gamma`) or automatic Kalata steady-state gains from `maneuverability` and `measurement_noise`.
* Supports scalar and multi-dimensional operation and rejects non-finite inputs.

## Specifications

* **Header & Standard:** `include/filter_abg.h` (C99)
* **Data Type & Buffer:** `csc_real_t` (`FILTER_ABG_BUFFER_SIZE(dim)` elements)
* **Output Structs:** `filter_abg_output_t` (N-D) and `filter_abg_output_scalar_t` (1-D)

### Kinematic Equations

```text
x_pred = x[k-1] + dt * v[k-1] + 0.5 * dt^2 * a[k-1]
v_pred = v[k-1] + dt * a[k-1]
r      = z[k] - x_pred
x[k]   = x_pred + alpha * r
v[k]   = v_pred + (beta / dt) * r
a[k]   = a[k-1] + (2 * gamma / dt^2) * r
```

### Parameters, Units, and Domains

| Symbol / Field | Unit | Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `dim` | — | `> 0` | Mandatory |
| `mode` | — | `DIRECT` or `STATISTICAL` | `FILTER_ABG_INIT_DIRECT` |
| `sample_period_s` (`dt`) | `s` | `> 0` | Mandatory |
| `memory_buffer` | — | Size `FILTER_ABG_BUFFER_SIZE(dim)` | Mandatory for `init` |
| `position`, `velocity`, `acceleration` | `[unit]`, `[unit/s]`, `[unit/s^2]` | Finite | Output / `set_state` |
| `direct.alpha`, `beta`, `gamma` | — | `a in (0,1)`, `b,g > 0`, `2a+b+0.5g < 4` | Mandatory in `DIRECT` |
| `statistical.maneuverability`, `measurement_noise` | — | Both `> 0` | Mandatory in `STATISTICAL` |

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
