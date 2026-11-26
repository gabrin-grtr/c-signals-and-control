# C Signals and Control Library

Modular C library collection for signal filtering, state estimation, and dynamic system control. Runs in any standard C environment (desktop, Linux, or microcontrollers).

**Tags:** `c`, `dsp`, `filtering`, `estimation`, `madgwick`, `pid`, `imc`, `control-systems`, `robotics`

## Included Modules

| Module | Domain | Description |
| :--- | :--- | :--- |
| `filter_lpf` | Signal Processing | Smooths signals by removing high-frequency noise |
| `filter_ema` | Signal Processing | Smooths readings while giving higher weight to recent samples |
| `filter_abg` | Observers | Estimates position, velocity, and acceleration from position measurements |
| `att_madgwick` | Attitude Estimation | Computes 3D orientation by fusing inertial and magnetic sensors |
| `ctrl_pid` | Control | Regulates physical variables toward a reference using PID control |
| `ctrl_imc` | Control | Regulates first-order systems from physical plant parameters |

## Specifications

* Language: C99
* Build system: CMake 3.16 or higher

## Quick Start

Configure, build, and run unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

### Integration in Specific Environments

* **ESP-IDF:** Add the repository path to `EXTRA_COMPONENT_DIRS` in your project's root `CMakeLists.txt` and list the required modules in `REQUIRES`.
* **Other microcontrollers (STM32, bare-metal):** Include the `include/` directory and the `src/` files of the module you need directly.

## License and Contact

Distributed under the Apache-2.0 license (see `LICENSE`).

* Author: Gabriel Rincon (Gartur)
* Email: `gabrin.grtr@gmail.com`
* GitHub: https://github.com/gabrin-grtr
