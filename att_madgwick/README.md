# Madgwick Attitude Estimator

Estimates 3D orientation (roll, pitch, yaw, and unit quaternion) by integrating angular velocity from a gyroscope and correcting drift with accelerometer gravity and optional magnetometer heading measurements.

Use `att_madgwick` on drones, robots, or handheld devices equipped with a 6-DOF IMU or 9-DOF MARG sensor.

## Mathematical Model

At each sampling period $\Delta t = \text{sample\_period\_s}$, the estimator updates the unit quaternion $\mathbf{q} = [q_0, q_1, q_2, q_3]^\top = [w, x, y, z]^\top$ by fusing gyroscope integration with a gradient-descent correction step weighted by $\beta$:

$$
\dot{\mathbf{q}} = \frac{1}{2} \, \mathbf{q} \otimes \begin{bmatrix} 0 \\ \omega_x \\ \omega_y \\ \omega_z \end{bmatrix} - \beta \, \frac{\nabla f(\mathbf{q}, \hat{\mathbf{a}}, \hat{\mathbf{m}})}{\|\nabla f(\mathbf{q}, \hat{\mathbf{a}}, \hat{\mathbf{m}})\|}
$$

$$
\mathbf{q}[k] = \text{normalize}\Big(\mathbf{q}[k-1] + \dot{\mathbf{q}} \, \Delta t\Big)
$$

Euler angles are extracted using the intrinsic ZYX aerospace convention:

$$
\begin{aligned}
\text{roll} &= \operatorname{atan2}\big(2(q_0 q_1 + q_2 q_3),\, 1 - 2(q_1^2 + q_2^2)\big) \\
\text{pitch} &= \arcsin\big(\text{clamp}(2(q_0 q_2 - q_3 q_1),\, -1,\, 1)\big) \\
\text{yaw} &= \operatorname{atan2}\big(2(q_0 q_3 + q_1 q_2),\, 1 - 2(q_2^2 + q_3^2)\big)
\end{aligned}
$$

## Sensor Fusion Modes & Coordinate Remapping

* **6-DOF IMU (`att_madgwick_update_6dof`):** fuses gyroscope and accelerometer; tracks roll and pitch without magnetic drift correction on yaw.
* **9-DOF MARG (`att_madgwick_update_9dof`):** fuses gyroscope, accelerometer, and magnetometer; automatically falls back to 6-DOF if the magnetic vector norm is near zero (`< 1e-6`).
* **Free-fall guard:** skips accelerometer gradient correction when $\|\mathbf{a}\|^2 \le 10^{-6}$ to prevent division by zero.
* **PCB axis remapping (`att_madgwick_axis_remap_t`):** maps physical sensor axes (`ATT_MADGWICK_AXIS_X/Y/Z` with sign `+1` or `-1`) into your vehicle's body frame before fusion.
* **Non-finite protection:** rejects `NaN`/`Inf` sensor readings with `CSC_ERR_NON_FINITE` and sets `CSC_FAULT_NON_FINITE_INPUT` without corrupting $\mathbf{q}$.

## Specifications & Configuration

| Property | Details |
| :--- | :--- |
| Header | `include/att_madgwick.h` |
| Standard | C99 (`core/include/csc_types.h`) |
| Numeric type | `float` |
| Static storage | `att_madgwick_storage_t` (caller-owned, zero heap by default) |
| Quaternion layout | `[q0, q1, q2, q3] = [w, x, y, z]` (unit norm, identity `[1, 0, 0, 0]`) |
| Euler convention | Intrinsic ZYX (`roll` X, `pitch` Y in $[-\pi/2, \pi/2]$, `yaw` Z) |

### Parameters, Units, and Domains

| Field / Input | Unit | Valid Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `sample_period_s` ($\Delta t$) | $\text{s}$ | `> 0` | Mandatory |
| `beta` | — | `>= 0` (typical `0.03–0.2`) | `0` $\rightarrow$ `0.1` |
| `remap` | — | `source_axis` in `0..2`, `sign` in `{+1, -1}` | All zero $\rightarrow$ identity (`+X, +Y, +Z`) |
| `gx, gy, gz` | $\text{rad/s}$ | Finite | Runtime input |
| `ax, ay, az` | $\text{m/s}^2$ or $g$ | Finite | Runtime input |
| `mx, my, mz` | $\mu\text{T}$ or normalized | Finite | Runtime input (9-DOF) |

## Core API Reference

### Lifecycle

* `att_madgwick_init(storage, config, &ahrs)` — initializes an estimator instance in caller-owned `att_madgwick_storage_t` (zero heap).
* `att_madgwick_deinit(ahrs)` — marks a statically initialized instance as uninitialized.
* `att_madgwick_create(config, &ahrs)` / `att_madgwick_destroy(ahrs)` — optional heap-allocated lifecycle when `CSC_ENABLE_DYNAMIC_ALLOC=1`.
* `att_madgwick_reset(ahrs)` — resets orientation to identity `[1, 0, 0, 0]` and clears fault flags.

### Updates & Remapping

* `att_madgwick_update_6dof(ahrs, gx, gy, gz, ax, ay, az)` — advances one 6-DOF IMU step.
* `att_madgwick_update_9dof(ahrs, gx, gy, gz, ax, ay, az, mx, my, mz)` — advances one 9-DOF MARG step.
* `att_madgwick_remap_vector(&remap, in_vec, out_vec)` — standalone helper to remap a 3D sensor vector into body coordinates.

### Orientation & Telemetry

* `att_madgwick_get_quaternion(ahrs, &q)` — retrieves the current normalized quaternion.
* `att_madgwick_get_euler_rad(ahrs, &euler)` / `att_madgwick_get_euler_deg(ahrs, &euler)` — converts current orientation to Euler angles in radians or degrees.
* `att_madgwick_get_fault_flags(ahrs, &flags)` / `att_madgwick_clear_fault_flags(ahrs)` — reads or clears sticky `csc_fault_flags_t`.

## Quick Start

### 6-DOF Example (Default Identity Frame)

Allocate `att_madgwick_storage_t`, use `ATT_MADGWICK_CONFIG_DEFAULT` (which sets `beta = 0.1` and identity axis mapping), feed IMU samples, and read Euler angles in degrees:

```c
#include "att_madgwick.h"

static att_madgwick_storage_t ahrs_storage;
att_madgwick_config_t cfg = ATT_MADGWICK_CONFIG_DEFAULT(0.01f);

att_madgwick_handle_t ahrs = NULL;
if (att_madgwick_init(&ahrs_storage, &cfg, &ahrs) == CSC_OK) {
    att_madgwick_update_6dof(ahrs, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 9.81f);

    att_madgwick_euler_t euler = {0};
    att_madgwick_get_euler_deg(ahrs, &euler);
    att_madgwick_deinit(ahrs);
}
```

### Custom PCB Axis Remapping Example

When the IMU chip is mounted rotated $90^\circ$ on the PCB, configure `remap` once at initialization:

```c
att_madgwick_config_t cfg_rot = {
    .sample_period_s = 0.01f,
    .beta = 0.08f,
    .remap = {
        .x_axis = { .source_axis = ATT_MADGWICK_AXIS_Y, .sign =  1 },
        .y_axis = { .source_axis = ATT_MADGWICK_AXIS_X, .sign = -1 },
        .z_axis = { .source_axis = ATT_MADGWICK_AXIS_Z, .sign =  1 },
    },
};
```

## Building, Testing & Integration

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

* **CMake:** link `csc::att_madgwick` for this module alone, or `csc::all` for the full collection.
* **ESP-IDF:** add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `att_madgwick` inside `components/`.
* **Bare-metal (STM32, RP2xxx):** add `core/include/`, `att_madgwick/include/`, and `att_madgwick/src/att_madgwick.c` to your build.
