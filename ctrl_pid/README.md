# N-Dimensional PID Controller

Regulates one or more physical variables such as motor speed, position, or temperature toward target setpoints using proportional, integral, and derivative feedback.

## Features

* Anti-windup clamping pauses integral accumulation when the output saturates in the error direction.
* Computes the derivative term on the measurement `y` to avoid output spikes on setpoint steps.
* Supports external derivative input, feedforward signals, slew-rate limiting, non-finite input rejection, and safe-state fallback.

## Specifications

* **Header & Standard:** `include/ctrl_pid.h` (C99)
* **Data Type & Buffer:** `csc_real_t` (`float` by default, `double` if `CSC_USE_DOUBLE=ON`); `CTRL_PID_BUFFER_SIZE(dim)` elements

### Control Law

```text
e[k] = r[k] - y[k]
P[k] = kp * e[k]
D[k] = -kd * (y[k] - y[k-1]) / dt
u[k] = clamp(P[k] + I[k-1] + D[k] + ff[k], out_min, out_max)
I[k] = I[k-1] + ki * e[k] * dt   (paused when saturated in error direction)
```

### Parameters, Units, and Domains

| Symbol / Field | Unit | Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `dim` | — | `> 0` | Mandatory |
| `sample_period_s` (`dt`) | `s` | `> 0` | Mandatory |
| `memory_buffer` | — | Size `CTRL_PID_BUFFER_SIZE(dim)` | Mandatory for `init` |
| `r`, `y` | `[y]` | Finite | Runtime input |
| `u`, `ff`, `safe_output` | `[u]` | Finite | `ff = 0`, `safe_output = 0` |
| `kp` | `[u/y]` | Finite | `0` |
| `ki` | `[u/(y*s)]` | Finite | `0` |
| `kd` | `[u*s/y]` | Finite | `0` |
| `out_min`, `out_max` | `[u]` | `out_max > out_min` | Both `0` (unbounded) |
| `max_rate_per_s` | `[u/s]` | Finite | `<= 0` (disabled) |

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
