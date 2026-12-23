# Physics Train Motorgen

Physics-based railway VVVF traction motor sound generation. The target is the sound heard inside a passenger cabin, modeled through the chain from inverter and motor electrical behavior to structural vibration and cabin acoustics.

## Phase 1 foundation

- C++20 / CMake with Ubuntu and Windows CI.
- JSON vehicle profiles, schema, and finite/range validation.
- Operating point inputs: speed, acceleration, notch, motoring/coast/electric braking.
- Induction-machine quasi-steady equivalent-circuit estimate.
- PMSM steady-state dq estimate with simplified voltage/current limiting.
- Simplified 2-level and 3-level inverter phase switching representations.
- Sinusoidal averaged output, asynchronous carrier PWM, synchronous carrier PWM, overmodulation clamp, and one-pulse mode.
- Fixed-step time-series simulation API with a bounded sample count.
- Regression checks for kinematic reference frequency, synchronous speed, acceleration response, operating-mode signs, PWM switching activity, and invalid inputs.

## Validation scope and limitations

The independent kinematic reference checks validate the conversion from vehicle speed through wheel and gear ratio to rotor speed, and from rotor speed/slip to stator electrical frequency. These are exact kinematic relations within the configured gearing assumptions. The tests do not independently validate the equivalent-circuit torque/current solution against a trusted motor solver or measured motor data; no quantified torque/current accuracy claim is made.

PWM tests currently check switching-state bounds and relative transition behavior at a fixed sample rate. They are not a full harmonic-spectrum conformance test and do not validate dead time, semiconductor commutation, neutral-point balancing, device voltage drops, or thermal effects. The 3-level implementation is a simplified phase-state abstraction, not a complete NPC inverter.

The induction model is quasi-steady and does not integrate transient rotor flux, saturation, temperature dependence, losses, or controller dynamics. The PMSM model is a simplified steady-state dq estimate without MTPA, field weakening, or a dynamic current controller. The acceleration input is used as a constant-acceleration speed projection over the requested time; it is not a vehicle dynamics or traction-control model. Coast currently sets commanded electromagnetic torque/current to zero rather than simulating freewheel losses.

Generic profile values are assumptions for software bring-up, not measured vehicle data. Real-vehicle accuracy requires validated parameters and comparison with measurements or an independently validated reference solver.

## Build

```sh
cmake -S . -B build -DPTM_BUILD_TESTS=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
./build/ptm_simulate profiles/generic-induction.json
```

CMake fetches nlohmann/json 3.11.3 at configure time.


## Phase 1 reference and validation scope

Phase 1 has automated regression coverage for kinematics, a deterministic 720-case parameter sweep, JSON Schema/runtime acceptance parity, and analytical fixed-point references for induction and PMSM torque/current/flux. See [PHASE1_REFERENCE.md](PHASE1_REFERENCE.md) for equations, assumptions and tolerances.

The analytical reference points are independent closed-form calculations at representative fixed operating points. They are not measured vehicle data, FEM results, or a comparison against a separately maintained motor solver. The model remains a steady-state engineering approximation; transient flux integration, saturation, thermal effects, dead time/device drops, detailed inverter balancing and full motor control are not included. PWM tests check representative switching behavior and spectral component presence, not a complete harmonic compliance envelope for every topology and modulation mode.
