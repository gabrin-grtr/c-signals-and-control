# Madgwick Attitude Estimator

Estimates 3D orientation by integrating gyroscope angular rates and correcting drift with accelerometer gravity and optional magnetometer heading measurements.

## Features

* Operates in 6-DOF mode (accelerometer and gyroscope) or 9-DOF mode (with magnetometer; falls back to 6-DOF if magnetic norm is near zero).
* Includes geometric axis remapping to align physical PCB sensor axes with the vehicle or system body frame.
* Outputs orientation in unit quaternions and intrinsic ZYX Euler angles, and rejects non-finite inputs.

## Specifications

* **Header & Standard:** `include/att_madgwick.h` (C99)
* **Data Type:** `float`
* **Output Formats:** unit quaternion `[q0, q1, q2, q3] = [w, x, y, z]` and intrinsic ZYX Euler angles (`roll` X, `pitch` Y in `[-pi/2, pi/2]`, `yaw` Z)

### Parameters, Units, and Domains

| Symbol / Field | Unit | Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `sample_period_s` (`dt`) | `s` | `> 0` | Mandatory |
| `beta` | — | `>= 0` | `0` -> `0.1` |
| `remap` | — | Axis `0..2`, sign `+1 / -1` | All zero -> identity (`+X, +Y, +Z`) |
| `gx, gy, gz` | `rad/s` | Finite | Runtime input |
| `ax, ay, az` | `m/s^2` or `g` | Finite | Runtime input |
| `mx, my, mz` | `uT` or normalized | Finite | Runtime input (9-DOF) |

## Quick Start

```c
#include "att_madgwick.h"

static att_madgwick_storage_t ahrs_storage;
att_madgwick_config_t cfg = ATT_MADGWICK_CONFIG_DEFAULT(0.01f);

att_madgwick_handle_t ahrs = NULL;
att_madgwick_init(&ahrs_storage, &cfg, &ahrs);

att_madgwick_update_6dof(ahrs, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 9.81f);
att_madgwick_euler_t euler = {0};
att_madgwick_get_euler_deg(ahrs, &euler);
```

## Building and Testing

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

### Integration in Specific Environments

* **ESP-IDF:** Add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `att_madgwick` in your `components/` directory.
