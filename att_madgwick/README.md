# Madgwick Attitude Estimator

Fuses inertial and magnetic measurements to estimate 3D orientation in quaternions and Euler angles.

## Features

* Operates in 6-DOF mode (accelerometer and gyroscope) or 9-DOF mode (with magnetometer).
* Includes geometric axis remapping to align the sensor with the vehicle or system frame.
* Outputs orientation in unit quaternions, radians, and degrees.

## Specifications

* Header: `include/att_madgwick.h`
* Standard: C99
* Data type: `float`
* Input units: gyroscope (`[rad/s]`), accelerometer (`[m/s^2]` or `[g]`), magnetometer (`[uT]`), `sample_period_s` (`[s]`, `> 0`), `beta` (dimensionless, `> 0`)
* Output format: unit quaternion `[q0, q1, q2, q3]` (`[w, x, y, z]`) and Euler angles (`[rad]` or `[deg]`)

## Quick Start

```c
#include "att_madgwick.h"

att_madgwick_config_t cfg = {
    .sample_period_s = 0.01f,
    .beta = 0.1f,
    .remap = {
        .x_axis = { ATT_MADGWICK_AXIS_X, 1 },
        .y_axis = { ATT_MADGWICK_AXIS_Y, 1 },
        .z_axis = { ATT_MADGWICK_AXIS_Z, 1 },
    },
};
att_madgwick_handle_t ahrs = NULL;
att_madgwick_init(&cfg, &ahrs);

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

* **ESP-IDF:** Add the module path to `EXTRA_COMPONENT_DIRS` or place it inside your project's `components/` directory.
