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

## Phase 2: first electromagnetic-to-cabin spectral path

The initial Phase 2 slice adds `AcousticModel` as a frequency-domain chain:
electrical flux -> simplified Maxwell-stress force -> motor modal response ->
bogie response -> body response -> cabin response. It emits discrete spectral
lines, including the twice-electrical-frequency force component and simplified
carrier sidebands, with separate left/right listener gains and phase delays.

The Maxwell estimate uses
`p = B^2 / (2 mu0)` and `F = p A_eff`. The configured effective area and
flux-density conversion are lumped assumptions; this is not a spatial air-gap
field solution. Each structural/acoustic stage uses a configurable sum of
single-degree-of-freedom modal magnifications. Modal gains and stage gains are
engineering placeholders, not measured transfer functions.

This first slice is deliberately **not** a calibrated cabin waveform. It does
not yet model spatial force orders, stator slotting, detailed PWM harmonic
families, gear mesh/bearing/fan sources, distributed 3D structural paths,
diffuse/reflected cabin fields, or measured transfer-function identification.
It is a deterministic spectral backbone for those additions. The Phase 2
scope and remaining acceptance work are tracked in
[Issue #2](https://github.com/nestaida4096/physics-train-motorgen/issues/2).

## Phase 2 staged implementation

Phase 2 is being executed in two gated stages. **Stage 1 covers work packages 1–3**: expanded electromagnetic force orders/PWM sidebands, auxiliary gear/bearing/fan source lines, and optional measured transfer-function curve inputs for each transmission stage. The current source amplitudes and default modal parameters remain generic placeholders; the source and transfer interfaces are not evidence of vehicle calibration.

Stage 1 reference: [PHASE2_STAGE1_REFERENCE.md](docs/PHASE2_STAGE1_REFERENCE.md). Stage 2 (cabin reflections/spatial geometry, diagnostics/visualization, parameter sweeps and full CI acceptance) starts only after Stage 1 implementation and CI validation.


## Phase 2 Stage 2: cabin acoustics and diagnostics

The cabin model now includes configurable rectangular cabin geometry, source/listener positions, separate left/right ear locations, and direct plus six first-order image-source reflections. Reflected pressures are summed as complex phasors using path-length phase and configurable wall/floor/ceiling pressure-reflection coefficients.

The `ptm_acoustic_report` executable exports per-line spectrum/SPL diagnostics to CSV, a log-frequency left/right SPL plot to SVG, and a deterministic sweep across speed, notch, induction/PMSM motor family and all five supported PWM modes. Example: `./build/ptm_acoustic_report profiles/generic-induction.json acoustic-spectrum.csv acoustic-sweep.csv acoustic-spectrum.svg`.

These results are diagnostic spectral lines, not broadband SPL or a playable waveform. The room model is first-order only; it does not include diffuse reverberation, frequency-dependent absorption, scattering, HRTFs or measured cabin impulse responses. Generic source, structural and room parameters are not vehicle calibration. See [PHASE2_STAGE2_REFERENCE.md](docs/PHASE2_STAGE2_REFERENCE.md).


## Phase 3 Stage 1: offline PCM and WAV

The `ptm_render_wav` executable converts the Phase 2 left/right cabin spectral lines into deterministic stereo additive synthesis and writes RIFF/WAVE integer PCM. Defaults are 48 kHz, 24-bit stereo and 2 seconds, with short fade-in/out and peak protection. 16-bit and 24-bit PCM are supported.

Example:

```sh
./build/ptm_render_wav profiles/generic-induction.json train-motor.wav 2.0 48000
```

The CLI reports frame count, peak, applied gain and clipped sample count. The output is a playable spectral-line approximation, not a measured recording or a continuous transient motor simulation. See [PHASE3_STAGE1_REFERENCE.md](docs/PHASE3_STAGE1_REFERENCE.md). Real-time audio-device playback and lock-free streaming are Stage 2.


## Phase 3 Stage 2: real-time playback

The real-time path uses a fixed-capacity SPSC ring buffer and miniaudio 0.11.22. The producer runs outside the audio callback; the callback only copies stereo float frames and zero-fills underruns. It performs no application-level allocation, blocking, logging or mutex acquisition. Underrun and overrun frame counters are exposed for diagnostics.

Builds use the native miniaudio backend (WASAPI on Windows and available native backends such as ALSA on Linux). Linux builds require ALSA development headers. The CI workflow installs `libasound2-dev` on Ubuntu. CI validates compilation and ring-buffer behavior; it does not open a physical playback device.

Example on a machine with an available audio device:

```sh
./build/ptm_realtime_play profiles/generic-induction.json 2.0 48000
```

The command renders PCM, streams it through the ring buffer, plays through the default output device and reports underrun/overrun counts. Device availability, latency and audible quality require manual hardware validation. See [PHASE3_STAGE2_REFERENCE.md](docs/PHASE3_STAGE2_REFERENCE.md).


## Interactive live playback (Phase 3)

Two control front ends are available:

- `ptm_live_play`: line-oriented console control.
- `ptm_live_gui`: browser-based control panel for speed, acceleration, notch and motoring/coast/electric-brake mode.

Run the GUI on Windows:

```powershell
.\build\Release\ptm_live_gui.exe profiles/generic-induction.json
```

Run on Linux:

```sh
./build/ptm_live_gui profiles/generic-induction.json
```

Open `http://127.0.0.1:8765/` in a browser. An optional second argument selects a port from 1024 to 65535. The HTTP server binds only to loopback; it is not exposed to the LAN. The page polls playback diagnostics and sends control updates to the local process. The audio callback remains independent of HTTP and GUI processing.

Speed is displayed in km/h and converted to m/s internally. Acceleration is in m/s², and notch is normalized to 0–100%. The generic profile remains an assumed software test profile, not measured vehicle data. GUI startup, browser/device behavior and long-duration playback still require physical-machine validation. See [PHASE3_LIVE_CONTROL_REFERENCE.md](docs/PHASE3_LIVE_CONTROL_REFERENCE.md).


## Phase 3 revised control foundations

The live-control core uses a master-controller vocabulary (EB, B8–B1, N, P1–P5). The operator sets the master-controller position only; vehicle speed and acceleration are calculated by the longitudinal vehicle-dynamics model.

The vehicle profile contains mass, rotating-mass allowance, motor count, drive efficiency, traction/braking force limits and Davis running-resistance coefficients. The generic values are assumed software-development parameters, not measured data for a real train. The model and its limits are documented in [PHASE3_STAGE3_VEHICLE_DYNAMICS.md](docs/PHASE3_STAGE3_VEHICLE_DYNAMICS.md).

Run the interactive console:

```sh
./build/ptm_live_play profiles/generic-induction.json
```

Example commands:

```text
master=P3
master=N
master=B4
master=EB
quit
```

Direct speed= and accel= commands are rejected because speed and acceleration are vehicle-model outputs. A brake-to-power transition requires an intermediate N position; EB remains latched until N resets it. The profile-driven PWM schedule selects asynchronous, synchronous and one-pulse operation from motor electrical frequency. The schedule thresholds remain configurable generic assumptions.

The initial WinUI 3 / Fluent Design shell is under ui/windows/PhysicsTrainMotorgen.WinUI; it remains a disconnected UI prototype. The browser-based ptm_live_gui now uses the same master-controller and vehicle-dynamics model as the console player and reports calculated speed, acceleration and traction force. The dedicated visual PWM schedule editor, WinUI/core integration, audio continuity proof and physical-device validation remain outstanding.


## Native desktop application

The supported interactive desktop target is the Windows WinUI 3 application under `ui/windows/PhysicsTrainMotorgen.WinUI`. It hosts the portable C++ simulation and real-time audio engine through `ptm_native_bridge.dll`. The deprecated local HTTP/browser GUI is disabled by default; it can only be built explicitly with `-DPTM_BUILD_LEGACY_WEB_GUI=ON`. Linux remains supported for the portable core and CLI.
