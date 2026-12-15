# N-Dimensional First-Order IMC Controller

Regulates first-order physical systems such as thermal chambers, DC motor velocity loops, or fluid levels toward a setpoint using physical plant parameters instead of manual PID tuning.

## Features

* Parameterized directly by static plant gain `kp`, plant time constant `tau_p`, and desired closed-loop time constant `tau_c`.
* Applies the Tustin-discretized incremental law `u[k] = u[k-1] + k1 * e[k] + k2 * e[k-1]`.
* Enforces per-channel output saturation, optional slew-rate limiting, non-finite input rejection, and safe-state fallback.

## Specifications

* Header: `include/ctrl_imc.h`
* Standard: C99
* Data type: `csc_real_t` (`CTRL_IMC_BUFFER_SIZE(dim)` elements)
* Variables & units: `r, y` in measurement units `[y]`; `u, out_min, out_max, safe_output` in actuator units `[u]`; `sample_period_s` in `[s]` (`> 0`); `plant_gain` (`kp`) in `[y/u]` (`!= 0`); `plant_time_constant_s` (`tau_p`) in `[s]` (`> 0`); `control_time_constant_s` (`tau_c`) in `[s]` (`> 0`)
* Mandatory fields: `dim` (`> 0`), `sample_period_s`, `plant_gain`, `plant_time_constant_s`, `control_time_constant_s`, `memory_buffer` (for `ctrl_imc_init`)
* Defaults when zero-initialized: `out_min = out_max = 0` (unbounded), `max_rate_per_s <= 0` (disabled), `safe_output = 0`
* Supported model: first-order without delay
* Limitations: does not support higher-order models or arbitrary transfer functions

## Quick Start

### Scalar Example

```c
#include "ctrl_imc.h"

static ctrl_imc_storage_t imc_storage;
static csc_real_t imc_buffer[CTRL_IMC_BUFFER_SIZE(1)];

ctrl_imc_config_t cfg = CTRL_IMC_CONFIG_DEFAULT(1, 0.01f, 1.2f, 0.25f, 0.10f, imc_buffer);
ctrl_imc_handle_t imc = NULL;
ctrl_imc_init(&imc_storage, &cfg, &imc);

csc_real_t u = 0.0f;
ctrl_imc_process_scalar(imc, 5.0f, 2.3f, &u);
```

### Multi-Channel Example

```c
static ctrl_imc_storage_t imc_2d_storage;
static csc_real_t imc_2d_buffer[CTRL_IMC_BUFFER_SIZE(2)];

const csc_real_t kp[2]    = { 1.2f, 0.8f };
const csc_real_t tau_p[2] = { 0.25f, 0.40f };
const csc_real_t tau_c[2] = { 0.10f, 0.15f };

ctrl_imc_config_t cfg_2d = {
    .dim = 2,
    .sample_period_s = 0.01f,
    .plant_gain_array = kp,
    .plant_time_constant_s_array = tau_p,
    .control_time_constant_s_array = tau_c,
    .out_min = -10.0f,
    .out_max = 10.0f,
    .memory_buffer = imc_2d_buffer,
};

ctrl_imc_handle_t imc_2d = NULL;
ctrl_imc_init(&imc_2d_storage, &cfg_2d, &imc_2d);

const csc_real_t ref[2]  = { 5.0f, 3.0f };
const csc_real_t meas[2] = { 2.3f, 1.1f };
csc_real_t u_2d[2] = {0};
ctrl_imc_process(imc_2d, ref, meas, u_2d);
```

## Building and Testing

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

### Integration in Specific Environments

* **ESP-IDF:** Add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `ctrl_imc` in your `components/` directory.
