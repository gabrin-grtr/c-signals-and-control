# Alpha-Beta-Gamma Tracking Filter

Estimates smooth position, velocity, and acceleration from noisy position measurements alone (such as encoders, ultrasonic rangers, or GPS coordinates), without matrix inversions or covariance storage.

Use `filter_abg` when you need clean velocity or acceleration estimates for state feedback or [`ctrl_pid`](../ctrl_pid/README.md) external derivative input.

## Mathematical Model

For each channel at sampling period $\Delta t = \text{sample\_period\_s}$, the filter predicts the next kinematic state and corrects it using the measurement residual $r[k]$:

$$
\begin{aligned}
x_{\text{pred}} &= x[k-1] + \Delta t \, v[k-1] + \frac{1}{2}\Delta t^2 \, a[k-1] \\
v_{\text{pred}} &= v[k-1] + \Delta t \, a[k-1] \\
r[k] &= z[k] - x_{\text{pred}} \\
x[k] &= x_{\text{pred}} + \alpha \, r[k] \\
v[k] &= v_{\text{pred}} + \frac{\beta}{\Delta t} \, r[k] \\
a[k] &= a[k-1] + \frac{2\gamma}{\Delta t^2} \, r[k]
\end{aligned}
$$

In statistical mode (`FILTER_ABG_INIT_STATISTICAL`), optimal steady-state gains are computed from the Kalata tracking index $\lambda = \frac{\Delta t^2 \cdot \text{maneuverability}}{\text{measurement\_noise}}$ by solving $2s^3 + (\lambda - 6)s^2 + (\lambda + 6)s - 2 = 0$ via Newton-Raphson:

$$
\alpha = 1 - s^2, \qquad \beta = 2(s^2 - 2s + 1), \qquad \gamma = \frac{\beta^2}{\alpha}
$$

## Output Structures & Initialization Modes

* **Direct mode (`FILTER_ABG_INIT_DIRECT`):** supply $\alpha, \beta, \gamma$ directly within the stability region $\alpha \in (0, 1)$, $\beta > 0$, $\gamma > 0$, and $2\alpha + \beta + 0.5\gamma < 4$.
* **Statistical mode (`FILTER_ABG_INIT_STATISTICAL`):** derive optimal steady-state gains automatically from process `maneuverability` and `measurement_noise`.
* **Flexible outputs:** in N-D mode, `filter_abg_output_t` holds caller-owned arrays `position`, `velocity`, and `acceleration`; any pointer may be `NULL` if that derivative is not needed. Scalar mode fills `filter_abg_output_scalar_t` directly.
* **Non-finite protection:** rejects `NaN`/`Inf` position measurements with `CSC_ERR_NON_FINITE` and sets `CSC_FAULT_NON_FINITE_INPUT` without corrupting state estimates.

## Specifications & Configuration

| Property | Details |
| :--- | :--- |
| Header | `include/filter_abg.h` |
| Standard | C99 (`core/include/csc_types.h`) |
| Numeric type | `csc_real_t` (`float` by default, `double` if `CSC_USE_DOUBLE=ON`) |
| State buffer | `FILTER_ABG_BUFFER_SIZE(dim)` elements of `csc_real_t` |
| Static storage | `filter_abg_storage_t` (caller-owned, zero heap by default) |

### Parameters, Units, and Domains

| Field | Unit | Valid Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `dim` | — | `> 0` | Mandatory |
| `mode` | — | `DIRECT` or `STATISTICAL` | `FILTER_ABG_INIT_DIRECT` |
| `sample_period_s` ($\Delta t$) | $\text{s}$ | `> 0` | Mandatory |
| `memory_buffer` | — | Size `FILTER_ABG_BUFFER_SIZE(dim)` | Mandatory for `init` |
| `direct.alpha`, `beta`, `gamma` | — | $\alpha \in (0,1)$, $\beta,\gamma > 0$, $2\alpha+\beta+0.5\gamma < 4$ | Mandatory in `DIRECT` |
| `statistical.maneuverability`, `measurement_noise` | — | Both `> 0` | Mandatory in `STATISTICAL` |
| `position`, `velocity`, `acceleration` | $[\text{unit}]$, $[\text{unit/s}]$, $[\text{unit/s}^2]$ | Finite | Output / `set_state` |

## Core API Reference

### Lifecycle

* `filter_abg_init(storage, config, &filter)` — initializes the observer in caller-owned `filter_abg_storage_t` and `config->memory_buffer`.
* `filter_abg_deinit(filter)` — marks a statically initialized observer as uninitialized.
* `filter_abg_create(config, &filter)` / `filter_abg_destroy(filter)` — optional heap-allocated lifecycle when `CSC_ENABLE_DYNAMIC_ALLOC=1`.
* `filter_abg_reset(filter)` — zeros position, velocity, acceleration, and active fault flags.

### Execution & State

* `filter_abg_process(filter, raw_position, &out_state)` — processes an N-D position vector; `out_state` (or individual member pointers) may be `NULL`.
* `filter_abg_process_scalar(filter, raw_position, &out_state)` — single-channel convenience wrapper (requires `dim == 1`).
* `filter_abg_set_state(filter, pos, vel, acc)` / `filter_abg_set_state_scalar(...)` — seeds initial kinematic states (`NULL` pointers keep current values).
* `filter_abg_get_state(filter, &out_state)` / `filter_abg_get_state_scalar(...)` — retrieves current estimates without advancing a sample.
* `filter_abg_get_coefficients(filter, alpha, beta, gamma)` — retrieves computed $\alpha, \beta, \gamma$ per channel (any pointer may be `NULL`).
* `filter_abg_get_fault_flags(filter, &flags)` / `filter_abg_clear_fault_flags(filter)` — reads or clears sticky `csc_fault_flags_t`.

## Quick Start

### Scalar Example

Initialize a 1D ABG observer with `FILTER_ABG_CONFIG_DEFAULT` and read filtered position, velocity, and acceleration:

```c
#include "filter_abg.h"

static filter_abg_storage_t abg_storage;
static csc_real_t abg_buffer[FILTER_ABG_BUFFER_SIZE(1)];

filter_abg_config_t cfg = FILTER_ABG_CONFIG_DEFAULT(1, 0.01f, 0.4f, 0.1f, 0.01f, abg_buffer);
filter_abg_handle_t abg = NULL;

if (filter_abg_init(&abg_storage, &cfg, &abg) == CSC_OK) {
    filter_abg_output_scalar_t out = {0};
    filter_abg_process_scalar(abg, 1.25f, &out);
    filter_abg_deinit(abg);
}
```

### Multi-Channel Example

Track two axes simultaneously using `filter_abg_output_t` backed by caller-owned arrays:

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

## Building, Testing & Integration

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

* **CMake:** link `csc::filter_abg` for this module alone, or `csc::all` for the full collection.
* **ESP-IDF:** add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `filter_abg` inside `components/`.
* **Bare-metal (STM32, RP2xxx):** add `core/include/`, `filter_abg/include/`, and `filter_abg/src/filter_abg.c` to your build.
