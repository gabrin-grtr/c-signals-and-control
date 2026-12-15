# N-Dimensional First-Order IMC Controller

Regulates first-order physical plants such as thermal chambers, DC motor velocity loops, or fluid levels toward a setpoint. Instead of tuning PID gains by trial and error, you specify the plant's physical static gain, its time constant, and how fast you want the closed loop to respond.

Use `ctrl_imc` when you know the first-order dynamics of your system without significant dead time. For general-purpose loops or systems needing derivative-on-measurement and feedforward, use [`ctrl_pid`](../ctrl_pid/README.md).

## Mathematical Model

For a continuous first-order plant $G_p(s)$ and a first-order IMC tuning filter $F(s)$:

$$
G_p(s) = \frac{K_p}{\tau_p s + 1}, \qquad F(s) = \frac{1}{\tau_c s + 1}
$$

Discretizing the resulting controller $C(s) = \frac{\tau_p s + 1}{K_p \tau_c s}$ with the Tustin (bilinear) transform $s \approx \frac{2}{\Delta t}\frac{1 - z^{-1}}{1 + z^{-1}}$ gives the incremental difference equation per channel:

$$
\begin{aligned}
e[k] &= r[k] - y[k] \\
u_{\text{raw}}[k] &= u[k-1] + k_1 \, e[k] + k_2 \, e[k-1] \\
u[k] &= \text{rate\_limit}\Big(\text{clamp}(u_{\text{raw}}[k],\, u_{\min},\, u_{\max})\Big)
\end{aligned}
$$

where:

$$
k_1 = \frac{\Delta t}{2 \, \tau_c \, K_p} + \frac{\tau_p}{\tau_c \, K_p}, \qquad k_2 = \frac{\Delta t}{2 \, \tau_c \, K_p} - \frac{\tau_p}{\tau_c \, K_p}
$$

## Runtime Behavior, Safety & Scope

* **Incremental anti-windup:** uses the saturated previous output $u[k-1]$ directly in the recurrence, preventing integral windup when actuators saturate.
* **Slew-rate limiting & safe state:** supports `max_rate_per_s` clamping, explicit `ctrl_imc_enter_safe_state()`, and atomic rejection of `NaN`/`Inf` inputs (`CSC_ERR_NON_FINITE`).
* **Model scope:** supports first-order plants without dead time; higher-order models and transport delays are not supported in `v0.2.0`.

## Specifications & Configuration

| Property | Details |
| :--- | :--- |
| Header | `include/ctrl_imc.h` |
| Standard | C99 (`core/include/csc_types.h`) |
| Numeric type | `csc_real_t` (`float` by default, `double` if `CSC_USE_DOUBLE=ON`) |
| State buffer | `CTRL_IMC_BUFFER_SIZE(dim)` elements of `csc_real_t` |
| Static storage | `ctrl_imc_storage_t` (caller-owned, zero heap by default) |

### Parameters, Units, and Domains

| Field | Unit | Valid Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `dim` | — | `> 0` | Mandatory |
| `sample_period_s` ($\Delta t$) | $\text{s}$ | `> 0` | Mandatory |
| `plant_gain` ($K_p$) | $[y/u]$ | $\|K_p\| \ge 10^{-6}$ | Mandatory |
| `plant_time_constant_s` ($\tau_p$) | $\text{s}$ | `> 0` | Mandatory |
| `control_time_constant_s` ($\tau_c$) | $\text{s}$ | `> 0` | Mandatory |
| `memory_buffer` | — | Size `CTRL_IMC_BUFFER_SIZE(dim)` | Mandatory for `init` |
| `out_min`, `out_max` | $[u]$ | `out_max > out_min` | Both `0` (unbounded) |
| `max_rate_per_s` | $[u/\text{s}]$ | Finite | `<= 0` (disabled) |
| `safe_output` | $[u]$ | Finite | `0` |

## Core API Reference

### Lifecycle

* `ctrl_imc_init(storage, config, &imc)` — initializes an IMC instance using caller-owned `ctrl_imc_storage_t` and `config->memory_buffer`.
* `ctrl_imc_deinit(imc)` — marks a statically initialized instance as uninitialized.
* `ctrl_imc_create(config, &imc)` / `ctrl_imc_destroy(imc)` — optional heap-allocated lifecycle when `CSC_ENABLE_DYNAMIC_ALLOC=1`.
* `ctrl_imc_reset(imc)` — zeros stored previous output, previous error, and fault flags.

### Execution

* `ctrl_imc_process(imc, references, measurements, out_control_signals)` — computes control outputs for all `dim` channels.
* `ctrl_imc_process_scalar(imc, reference, measurement, &out_control_signal)` — single-channel convenience wrapper (requires `dim == 1`).

### Configuration, Safety & Telemetry

* `ctrl_imc_set_limits(imc, out_min, out_max)` — updates saturation bounds uniformly across channels.
* `ctrl_imc_set_rate_limit(imc, max_rate_per_s)` / `ctrl_imc_set_safe_output(imc, safe_output)` — updates safety parameters at runtime.
* `ctrl_imc_enter_safe_state(imc)` / `ctrl_imc_clear_safe_state(imc)` — latches or clears safe-state output mode.
* `ctrl_imc_get_fault_flags(imc, &flags)` / `ctrl_imc_clear_fault_flags(imc)` — reads or clears sticky `csc_fault_flags_t`.
* `ctrl_imc_get_last_output(imc, ch, &val)` / `ctrl_imc_is_saturated(imc, ch, &sat)` — read-only channel diagnostics.

## Quick Start

### Scalar Example

Initialize a 1D controller for a plant with gain $K_p = 1.2$, time constant $\tau_p = 0.25\text{ s}$, and closed-loop target $\tau_c = 0.10\text{ s}$:

```c
#include "ctrl_imc.h"

static ctrl_imc_storage_t imc_storage;
static csc_real_t imc_buffer[CTRL_IMC_BUFFER_SIZE(1)];

ctrl_imc_config_t cfg = CTRL_IMC_CONFIG_DEFAULT(1, 0.01f, 1.2f, 0.25f, 0.10f, imc_buffer);
cfg.out_min = -10.0f;
cfg.out_max = 10.0f;

ctrl_imc_handle_t imc = NULL;
if (ctrl_imc_init(&imc_storage, &cfg, &imc) == CSC_OK) {
    csc_real_t u = 0.0f;
    ctrl_imc_process_scalar(imc, 5.0f, 2.3f, &u);
    ctrl_imc_deinit(imc);
}
```

### Multi-Channel Example

Provide per-channel parameter arrays when multiple independent first-order loops run at the same sampling rate:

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

## Building, Testing & Integration

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

* **CMake:** link `csc::ctrl_imc` for this module alone, or `csc::all` for the full collection.
* **ESP-IDF:** add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `ctrl_imc` inside `components/`.
* **Bare-metal (STM32, RP2xxx):** add `core/include/`, `ctrl_imc/include/`, and `ctrl_imc/src/ctrl_imc.c` to your build.
