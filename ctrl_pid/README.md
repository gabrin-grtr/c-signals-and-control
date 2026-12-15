# N-Dimensional PID Controller

Regulates one or more physical variables such as motor speed, position, or temperature toward target setpoints using proportional, integral, and derivative feedback.

## Features

* Computes `u = kp * e + ki * integral(e) - kd * dy/dt + ff`, where `e = r - y`.
* Stops integral accumulation when the output reaches saturation limits in the error direction.
* Computes the derivative term on the measurement `y` to avoid output spikes on setpoint steps.
* Supports external derivative input, feedforward signals, slew-rate limiting, non-finite input rejection, and safe-state fallback.

## Specifications

* Header: `include/ctrl_pid.h`
* Standard: C99
* Data type: `csc_real_t` (`float` by default, `double` if `CSC_USE_DOUBLE=ON`)
* Buffer size: `CTRL_PID_BUFFER_SIZE(dim)` elements of `csc_real_t`
* Variables & units: `r, y` in measurement units `[y]`; `u, ff, out_min, out_max, safe_output` in actuator units `[u]`; `sample_period_s` in `[s]` (`> 0`); `kp` in `[u/y]`; `ki` in `[u/(y*s)]`; `kd` in `[u*s/y]`; `max_rate_per_s` in `[u/s]`
* Mandatory fields: `dim` (`> 0`), `sample_period_s` (`> 0`), `memory_buffer` (for `ctrl_pid_init`)
* Defaults when zero-initialized: `kp = ki = kd = 0`, `out_min = out_max = 0` (unbounded), `max_rate_per_s <= 0` (disabled), `safe_output = 0`

## Quick Start

### Scalar Example

```c
#include "ctrl_pid.h"

static ctrl_pid_storage_t pid_storage;
static csc_real_t pid_buffer[CTRL_PID_BUFFER_SIZE(1)];

ctrl_pid_config_t cfg = {
    .dim = 1,
    .sample_period_s = 0.01f,
    .kp = 1.5f,
    .ki = 0.4f,
    .kd = 0.05f,
    .out_min = -100.0f,
    .out_max = 100.0f,
    .memory_buffer = pid_buffer,
};

ctrl_pid_handle_t pid = NULL;
ctrl_pid_init(&pid_storage, &cfg, &pid);

csc_real_t u = 0.0f;
ctrl_pid_process_scalar(pid, 10.0f, 8.2f, 0.0f, NULL, &u);
```

### Multi-Channel Example

```c
static ctrl_pid_storage_t pid_2d_storage;
static csc_real_t pid_2d_buffer[CTRL_PID_BUFFER_SIZE(2)];

const csc_real_t kp[2] = { 1.5f, 2.0f };
const csc_real_t ki[2] = { 0.4f, 0.6f };
const csc_real_t kd[2] = { 0.05f, 0.02f };

ctrl_pid_config_t cfg_2d = {
    .dim = 2,
    .sample_period_s = 0.01f,
    .kp_array = kp,
    .ki_array = ki,
    .kd_array = kd,
    .out_min = -100.0f,
    .out_max = 100.0f,
    .memory_buffer = pid_2d_buffer,
};

ctrl_pid_handle_t pid_2d = NULL;
ctrl_pid_init(&pid_2d_storage, &cfg_2d, &pid_2d);

const csc_real_t ref[2]  = { 10.0f, -5.0f };
const csc_real_t meas[2] = { 8.2f, -4.1f };
csc_real_t u_2d[2] = {0};
ctrl_pid_process(pid_2d, ref, meas, NULL, NULL, u_2d);
```

## Building and Testing

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

### Integration in Specific Environments

* **ESP-IDF:** Add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `ctrl_pid` in your `components/` directory.
