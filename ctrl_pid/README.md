# N-Dimensional PID Controller

Regulates one or more physical variables such as motor speed, position, or temperature toward target setpoints. Each channel runs an independent parallel Proportional-Integral-Derivative (PID) loop with built-in actuator and sensor safety protections.

Use `ctrl_pid` when you want direct tuning via gains ($K_p$, $K_i$, $K_d$) or when integrating external velocity observers and feedforward terms. For first-order plants characterized by physical time constants, consider [`ctrl_imc`](../ctrl_imc/README.md).

## Mathematical Model

At discrete sample $k$ with fixed sampling period $\Delta t = \text{sample\_period\_s}$, the controller computes the error $e[k] = r[k] - y[k]$ and updates each channel as:

$$
\begin{aligned}
P[k] &= K_p \, e[k] \\
D[k] &= -K_d \, \frac{y[k] - y[k-1]}{\Delta t} \quad (\text{or } -K_d \, \dot{y}_{\text{obs}}[k]) \\
u_{\text{unsat}}[k] &= P[k] + I[k-1] + D[k] + u_{\text{ff}}[k] \\
u[k] &= \text{rate\_limit}\Big(\text{clamp}(u_{\text{unsat}}[k],\, u_{\min},\, u_{\max})\Big) \\
I[k] &= \begin{cases}
I[k-1] & \text{if } u_{\text{unsat}}[k] > u_{\max} \text{ and } e[k] > 0 \\
I[k-1] & \text{if } u_{\text{unsat}}[k] < u_{\min} \text{ and } e[k] < 0 \\
I[k-1] + K_i \, e[k] \, \Delta t & \text{otherwise}
\end{cases}
\end{aligned}
$$

## Runtime Behavior & Safety

* **Anti-windup clamping:** pauses integral accumulation whenever the output saturates in the same direction as the error, preventing overshoot after sustained saturation.
* **Derivative on measurement:** differentiates $-y[k]$ instead of $e[k]$ so sudden setpoint steps do not cause derivative spikes.
* **Slew-rate limiting:** when `max_rate_per_s > 0`, clamps output changes between samples to $\pm \text{max\_rate\_per\_s} \cdot \Delta t$.
* **Non-finite protection:** if any input (`setpoints`, `measurements`, `feedforwards`, or `observer_derivatives`) is `NaN` or `Inf`, `ctrl_pid_process()` emits `safe_output` clamped to `[out_min, out_max]`, sets `CSC_FAULT_NON_FINITE_INPUT`, and returns `CSC_ERR_NON_FINITE` without corrupting internal state.
* **Safe state:** `ctrl_pid_enter_safe_state()` zeros integral accumulators and forces `safe_output` until `ctrl_pid_clear_safe_state()` or `ctrl_pid_reset()` is called.

## Specifications & Configuration

| Property | Details |
| :--- | :--- |
| Header | `include/ctrl_pid.h` |
| Standard | C99 (`core/include/csc_types.h`) |
| Numeric type | `csc_real_t` (`float` by default, `double` if `CSC_USE_DOUBLE=ON`) |
| State buffer | `CTRL_PID_BUFFER_SIZE(dim)` elements of `csc_real_t` |
| Static storage | `ctrl_pid_storage_t` (caller-owned, zero heap by default) |

### Parameters, Units, and Domains

| Field | Unit | Valid Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `dim` | — | `> 0` | Mandatory |
| `sample_period_s` ($\Delta t$) | $\text{s}$ | `> 0` | Mandatory |
| `memory_buffer` | — | Size `CTRL_PID_BUFFER_SIZE(dim)` | Mandatory for `init` |
| `kp` / `kp_array` | $[u/y]$ | Finite | `0` |
| `ki` / `ki_array` | $[u/(y \cdot \text{s})]$ | Finite | `0` |
| `kd` / `kd_array` | $[u \cdot \text{s}/y]$ | Finite | `0` |
| `out_min`, `out_max` | $[u]$ | `out_max > out_min` | Both `0` (unbounded) |
| `max_rate_per_s` | $[u/\text{s}]$ | Finite | `<= 0` (disabled) |
| `safe_output` | $[u]$ | Finite | `0` |

## Core API Reference

### Lifecycle

* `ctrl_pid_init(storage, config, &pid)` — initializes a PID instance in caller-owned `ctrl_pid_storage_t` and `config->memory_buffer` (zero heap). Returns `CSC_OK` or an error code.
* `ctrl_pid_deinit(pid)` — marks a statically initialized instance as uninitialized without freeing memory.
* `ctrl_pid_create(config, &pid)` / `ctrl_pid_destroy(pid)` — optional heap-allocated lifecycle available when `CSC_ENABLE_DYNAMIC_ALLOC=1`.
* `ctrl_pid_reset(pid)` — zeros integral accumulators, measurement history, previous outputs, and active fault flags.

### Execution

* `ctrl_pid_process(pid, setpoints, measurements, feedforwards, observer_derivatives, out_control_signals)` — computes control outputs for all `dim` channels. `feedforwards` and `observer_derivatives` may be `NULL`.
* `ctrl_pid_process_scalar(pid, setpoint, measurement, feedforward, observer_derivative, &out_control_signal)` — single-channel convenience wrapper (requires `dim == 1`).

### Configuration, Safety & Telemetry

* `ctrl_pid_set_gains(pid, kp, ki, kd)` / `ctrl_pid_set_gains_channel(pid, ch, kp, ki, kd)` — updates gains at runtime uniformly or per channel.
* `ctrl_pid_set_limits(pid, out_min, out_max)` / `ctrl_pid_set_limits_channel(pid, ch, out_min, out_max)` — updates output saturation limits at runtime.
* `ctrl_pid_set_rate_limit(pid, max_rate_per_s)` / `ctrl_pid_set_safe_output(pid, safe_output)` — updates safety limits at runtime.
* `ctrl_pid_enter_safe_state(pid)` / `ctrl_pid_clear_safe_state(pid)` — latches or clears explicit safe-state mode.
* `ctrl_pid_get_fault_flags(pid, &flags)` / `ctrl_pid_clear_fault_flags(pid)` — reads or clears sticky `csc_fault_flags_t` telemetry.
* `ctrl_pid_get_last_output(pid, ch, &val)`, `ctrl_pid_get_integral(pid, ch, &val)`, `ctrl_pid_is_saturated(pid, ch, &sat)` — read-only per-channel diagnostics.

## Quick Start

### Scalar Example

Allocate static storage and a `CTRL_PID_BUFFER_SIZE(1)` array, populate minimal defaults with `CTRL_PID_CONFIG_DEFAULT`, initialize, and run one control step:

```c
#include "ctrl_pid.h"

static ctrl_pid_storage_t pid_storage;
static csc_real_t pid_buffer[CTRL_PID_BUFFER_SIZE(1)];

ctrl_pid_config_t cfg = CTRL_PID_CONFIG_DEFAULT(1, 0.01f, 1.5f, 0.4f, 0.05f, pid_buffer);
cfg.out_min = -100.0f;
cfg.out_max = 100.0f;

ctrl_pid_handle_t pid = NULL;
if (ctrl_pid_init(&pid_storage, &cfg, &pid) == CSC_OK) {
    csc_real_t u = 0.0f;
    ctrl_pid_process_scalar(pid, 10.0f, 8.2f, 0.0f, NULL, &u);
    ctrl_pid_deinit(pid);
}
```

### Multi-Channel Example

Use per-channel gain arrays (`kp_array`, `ki_array`, `kd_array`) when different axes require independent tuning:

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

## Building, Testing & Integration

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

* **CMake:** link `csc::ctrl_pid` to include only this module, or `csc::all` for the full collection.
* **ESP-IDF:** add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `ctrl_pid` inside `components/`.
* **Bare-metal (STM32, RP2xxx):** add `core/include/`, `ctrl_pid/include/`, and `ctrl_pid/src/ctrl_pid.c` to your build.
