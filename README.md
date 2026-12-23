# Physics Train Motorgen

Physics-based railway VVVF traction motor sound generation. The project aims to model the chain from inverter and motor electrical behavior through structural vibration and cabin acoustics, then provide WAV, real-time, and BVE5-oriented outputs.

## Phase 1 foundation

This initial implementation provides:
- C++20 / CMake project and a cross-platform CI build.
- JSON vehicle profile loading and runtime validation.
- Operating-point input and a first-order electrical state estimator.
- Initial inverter/PWM and induction/PMSM profile types.
- Unit tests for operating states and invalid inputs.

**Model limitation:** the current electrical estimator is a Phase 1 scaffold, not a switching-level PWM solver or a validated induction/PMSM equivalent-circuit model. PWM mode and inverter level are represented in configuration but detailed switching waveforms, slip/flux dynamics, and calibrated motor parameters remain subsequent Phase 1 work. The included generic profile uses assumed values, not measured vehicle data.

## Build

```sh
cmake -S . -B build -DPTM_BUILD_TESTS=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
./build/ptm_simulate profiles/generic-induction.json
```

CMake fetches nlohmann/json 3.11.3 at configure time.
