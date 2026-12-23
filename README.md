# Physics Train Motorgen

Physics-based railway VVVF traction motor sound generation. The project aims to model the chain from inverter and motor electrical behavior through structural vibration and cabin acoustics, then provide WAV, real-time, and BVE5-oriented outputs.

## Phase 1 electrical foundation

- C++20 / CMake with Ubuntu and Windows CI.
- JSON vehicle profile loading and runtime validation.
- Sampled two-level and simplified three-level inverter phase states.
- Separate induction-machine slip/torque approximation and surface-PMSM Id=0 torque approximation.
- Tests for mode signs, coast state, slip range, phase-state range, and invalid inputs.

## Model limitations

The induction branch is a quasi-steady slip approximation, not a full per-phase equivalent-circuit solution or transient dq/rotor-flux model. The PMSM branch is an Id=0 surface-PMSM approximation; it does not yet integrate dq voltage equations, saliency, field weakening, current limits, or inverter control loops. Both branches are engineering scaffolds and require calibration against measured motor/inverter data before their outputs can be treated as quantitative.

The three-level inverter is simplified and does not implement NPC neutral-point balancing, dead time, semiconductor drops, or switching-device commutation. The selected PWM mode remains metadata; distinct modulation strategies are not yet implemented. The generic profile values are assumptions, not measured vehicle data.

## Build

```sh
cmake -S . -B build -DPTM_BUILD_TESTS=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
./build/ptm_simulate profiles/generic-induction.json
```

CMake fetches nlohmann/json 3.11.3 at configure time.
