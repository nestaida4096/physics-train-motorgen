# Phase 3 live-control reference

## Browser GUI

The `ptm_live_gui` executable serves a browser control panel from a loopback-only HTTP server. It shares the live electrical/acoustic/PCM producer architecture with the console player. The audio device callback only consumes the SPSC ring buffer and zero-fills if necessary; it never runs HTTP, GUI, model or control code.

Run on Windows:

```powershell
.\build\Release\ptm_live_gui.exe profiles/generic-induction.json
```

Run on Linux:

```sh
./build/ptm_live_gui profiles/generic-induction.json
```

Open `http://127.0.0.1:8765/`. An optional second argument chooses a port in [1024, 65535]. The server binds explicitly to `127.0.0.1`, not all network interfaces. The page has speed (km/h), acceleration (m/s²), notch (0–100%), motoring/coast/electric-brake controls, PWM modulation mode, asynchronous carrier frequency (300–12000 Hz), and an odd synchronous pulse ratio (3–31). Synchronous mode derives carrier frequency from the current electrical fundamental multiplied by the selected pulse ratio. PWM mode and carrier settings alter the modeled acoustic spectral families; they do not yet drive a transistor-level switching simulation or calibrated inverter loss model. It polls playback counters every 500 ms. Use the page's Stop button to request graceful audio drain and shutdown, or Ctrl+C to terminate the process.

The local server has no authentication because it is intended only for the local machine and is bound to loopback. Do not change the bind address to a LAN/public interface without adding authentication, origin/CSRF protections, and a security review.

## Console interface

`ptm_live_play` remains available for line-oriented control:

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

## Model and validation limitations

- The profile remains an assumed generic test profile unless independently calibrated; output is not measured vehicle audio.
- The electrical model is frequency-domain/steady-state. Acceleration is projected through its existing operating-point formula; this is not a transient motor/inverter state solver.
- Live phase continuity uses a per-source phase accumulator and a linear frequency ramp within each 10 ms block. The renderer analytically integrates the ramp into phase, then carries the resulting phase and terminal frequency into the next block. This reduces speed-ramp phase discontinuities but does not model full motor electromagnetic transient state.
- PWM acoustic output is a spectral approximation: asynchronous/synchronous/overmodulation modes emit carrier and sideband families; one-pulse emits low-order harmonics; sinusoidal averaged mode omits carrier lines. Detailed dead-time, device switching edges, DC-link ripple and measured acoustic transfer data remain outside this model.
- Live mode currently uses 48 kHz stereo and fixed 10 ms producer blocks.
- The browser UI is a local control surface, not a calibrated vehicle simulator or train-control system.
- Hosted CI builds both live front ends and checks their help paths; it does not open a physical audio device or browser. Device behavior, audible output, browser interaction and long-duration stability require manual validation.

The profile values and model output are engineering assumptions for software testing, not measured train data.
