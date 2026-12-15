# First-Order IMC Controller

First-order Internal Model Control (IMC) controller.

## Features

* Parameterized by static plant gain, dominant plant time constant, and desired closed-loop time constant.
* Applies Tustin discretization and per-channel output saturation.

## Specifications

* Header: `include/ctrl_imc.h`
* Standard: C99
* Data type: `float` (`CTRL_IMC_BUFFER_SIZE(dim)` elements)
* Units: `sample_period_s` (`[s]`), `plant_gain` (`[y/u]`), `plant_time_constant_s` (`[s]`), `control_time_constant_s` (`[s]`)
* Supported model: first-order without delay
* Limitations: does not support higher-order models or arbitrary transfer functions

## Quick Start

### Scalar Example

```c
#include "ctrl_imc.h"

ctrl_imc_config_t cfg = {
    .dim = 1,
    .sample_period_s = 0.01f,
    .plant_gain = 1.2f,
    .plant_time_constant_s = 0.25f,
    .control_time_constant_s = 0.10f,
    .out_min = -10.0f,
    .out_max = 10.0f,
};
ctrl_imc_handle_t imc = NULL;
ctrl_imc_init(&cfg, &imc);

float u = 0.0f;
ctrl_imc_process_scalar(imc, 5.0f, 2.3f, &u);
```

### Multi-Channel Example

```c
const float kp[2]   = { 1.2f, 0.8f };
const float tau_p[2]= { 0.25f, 0.40f };
const float tau_c[2]= { 0.10f, 0.15f };
ctrl_imc_config_t cfg_2d = {
    .dim = 2,
    .sample_period_s = 0.01f,
    .plant_gain_array = kp,
    .plant_time_constant_s_array = tau_p,
    .control_time_constant_s_array = tau_c,
    .out_min = -10.0f, .out_max = 10.0f,
};
ctrl_imc_handle_t imc_2d = NULL;
ctrl_imc_init(&cfg_2d, &imc_2d);

const float ref[2] = { 5.0f, 3.0f };
const float fb[2]  = { 2.3f, 1.1f };
float u_2d[2] = {0};
ctrl_imc_process(imc_2d, ref, fb, u_2d);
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
