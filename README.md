# Physics Train Motorgen

Physics-based railway VVVF traction motor sound generation. The project aims to model the chain from inverter and motor electrical behavior through structural vibration and cabin acoustics, then provide WAV, real-time, and BVE5-oriented outputs.

## Phase 1 electrical foundation (current implementation)

- C++20 / CMake project with Ubuntu and Windows CI.
- JSON vehicle-profile loading, a JSON Schema, and runtime parameter validation.
- Operating-point input for vehicle speed, acceleration, motoring/coast/electric braking, and notch.
- Induction-machine per-phase steady-state equivalent-circuit estimate using stator/rotor leakage, magnetizing branch, Thevenin reduction, and slip-dependent rotor resistance.
- PMSM steady-state dq estimate with voltage/current limiting; this is currently an Id=0-oriented approximation, not a complete drive controller.
- Two-level switching states and a simplified three-level phase-state representation.
- Separate simplified output paths for sinusoidal average voltage, asynchronous carrier comparison, synchronous carrier comparison, overmodulation clamp, and one-pulse operation.
- Automated tests for operating-mode signs, coast, slip sensitivity, motor outputs, PWM state bounds, and numerical finiteness over representative operating points.

## Model limitations and validation status

The current models are engineering approximations, not calibrated time-domain machine solvers. The induction model does not integrate transient rotor flux or controller dynamics and omits saturation, temperature dependence, iron/mechanical losses, and loss maps. The PMSM model does not yet implement a full current-control loop, MTPA, field weakening, or dynamic inverter-voltage feedback. The acceleration input is accepted but is not yet used by the electrical equations.

PWM modes are simplified and must not be interpreted as a validated semiconductor-level inverter simulation. The three-level representation does not model NPC neutral-point balancing, dead time, semiconductor drops, or device commutation. Carrier/pulse behavior and harmonic spectra still require independent waveform/reference validation. The current tests establish basic invariants and regression behavior; they do not establish a quantified error bound against measured motor data or a validated reference solver.

Generic profile values are assumptions for software bring-up, not measured vehicle data. Quantitative claims about a real vehicle require measured motor/inverter parameters and comparison against trusted reference calculations or measurements.

## Build

```sh
cmake -S . -B build -DPTM_BUILD_TESTS=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
./build/ptm_simulate profiles/generic-induction.json
```

CMake fetches nlohmann/json 3.11.3 at configure time.
