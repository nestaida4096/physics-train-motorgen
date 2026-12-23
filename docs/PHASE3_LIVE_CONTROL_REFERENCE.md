# Phase 3 live-control reference

## Scope

`ptm_live_play` adds an interactive control path on top of the existing miniaudio device and SPSC ring buffer. It accepts line-oriented commands while playback continues:

```text
speed=20 accel=0 notch=0.7 mode=motoring
speed=35 accel=0.4
mode=coast notch=0
mode=brake notch=0.35
quit
```

- `speed`: vehicle speed in m/s, accepted range 0–150.
- `accel`: acceleration in m/s², accepted range −3–3.
- `notch`: normalized demand, accepted range 0–1.
- `mode`: `motoring`, `coast`, or `brake`.
- Partial updates retain all unspecified control values.

The audio device callback remains limited to SPSC consumption and zero-fill. Control parsing, electrical/acoustic evaluation, PCM rendering, and transition crossfade run outside the callback. The producer pre-fills the ring before starting the device. A changed operating point is rendered for the same upcoming timeline interval and blended over the first 128 frames.

## Important model and runtime limitations

- The profile remains an assumed generic test profile unless independently calibrated; output is not measured vehicle audio.
- The current electrical model is frequency-domain/steady-state. Acceleration is projected through its existing operating-point formula; this is not a transient motor/inverter state solver.
- Phase alignment uses the current spectral frequency and elapsed timeline as an approximation. A future phase accumulator should integrate changing frequency across blocks for higher-fidelity acceleration sweeps.
- Live mode currently uses 48 kHz stereo and a fixed 10 ms producer block.
- The input console is line-oriented. It is not a GUI, joystick, keyboard-notch controller, or BVE integration.
- Physical-device long-duration latency and underrun testing remain manual. CI checks compilation, deterministic parser tests, and the CLI help path only.

## Validation

`ptm_phase3_live_control_tests` checks numeric parsing, partial updates, operating modes, finite values, and range rejection. Both Ubuntu and Windows CI build `ptm_live_play` and run its help smoke test. Hosted CI does not open a physical audio device.
