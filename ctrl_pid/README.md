# Multi-Dimensional PID Controller

Regulates one or more physical variables toward a target reference using proportional, integral, and derivative feedback.

## Features

* Stops integral accumulation when the output reaches saturation limits.
* Computes the derivative term on the measurement to avoid setpoint derivative kick.
* Supports external derivative injection, feedforward signals, and runtime gain updates.

## Specifications

* Header: `include/ctrl_pid.h`
* Standard: C99
* Sample period: `sample_period_s` in seconds

## Quick Start

```c
#include "ctrl_pid.h"

ctrl_pid_config_t cfg = {
    .dim = 1,
    .sample_period_s = 0.01f,
    .kp = 1.5f,
    .ki = 0.4f,
    .kd = 0.05f,
    .out_min = -100.0f,
    .out_max = 100.0f,
};
ctrl_pid_handle_t pid = NULL;
ctrl_pid_init(&cfg, &pid);

float u = 0.0f;
ctrl_pid_process_scalar(pid, 10.0f, 8.2f, 0.0f, false, 0.0f, &u);
```

### Multi-Channel Example

```c
const float kp[2] = { 1.5f, 2.0f };
const float ki[2] = { 0.4f, 0.6f };
const float kd[2] = { 0.05f, 0.02f };
ctrl_pid_config_t cfg_2d = {
    .dim = 2,
    .sample_period_s = 0.01f,
    .kp_array = kp, .ki_array = ki, .kd_array = kd,
    .out_min = -100.0f, .out_max = 100.0f,
};
ctrl_pid_handle_t pid_2d = NULL;
ctrl_pid_init(&cfg_2d, &pid_2d);

const float ref[2] = { 10.0f, -5.0f };
const float fb[2]  = { 8.2f, -4.1f };
float u_2d[2] = {0};
ctrl_pid_process(pid_2d, ref, fb, NULL, false, NULL, u_2d);
```

Build and run unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

### Integration in Specific Environments

* **ESP-IDF:** Add the module path to `EXTRA_COMPONENT_DIRS` or place it inside your project's `components/` directory.
