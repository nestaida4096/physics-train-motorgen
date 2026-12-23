# Phase 2 — Stage 2 reference (work packages 4–6)

## 4. Cabin reflections and listener geometry

The cabin is represented as a rectangular enclosure with configurable length, width and height. The source and listener coordinates are expressed in metres from the same corner. Left and right ear positions are offset by half the configured ear spacing along the cabin width axis.

The direct path is combined with six first-order image-source paths (front/rear/left/right/floor/ceiling). Each reflected pressure contribution uses a configurable pressure-reflection coefficient and a geometric distance ratio. Contributions are added as complex pressure phasors, with phase delay derived from path-length difference:

\[
\Delta\phi_i(f)=-\frac{2\pi f}{c}(r_i-r_0)
\]

The output includes the reflection gain and phase for each ear. The model does not yet include higher-order reflections, diffuse reverberation, frequency-dependent absorption, scattering, seats/occupants, head-related transfer functions, or a measured cabin impulse response. The six image paths are a deterministic first-order approximation, not a ray-tracing solution.

## 5. Diagnostics and visualization data

`ptm_acoustic_report` writes:
- `acoustic-spectrum.csv`: frequency, source label, force proxy, each structural-stage displacement, cabin pressure, left/right pressure, SPL, reflection gains and phase.
- `acoustic-sweep.csv`: operating speed/notch, induction/PMSM motor family and supported PWM mode paired with each source frequency, cabin pressure and left/right SPL.
- `acoustic-spectrum.svg`: log-frequency plot of left/right per-line SPL.

SPL is calculated per spectral line relative to 20 µPa:

\[
L_p=20\log_{10}(p/20\,\mu\mathrm{Pa})
\]

These are discrete-line pressure levels. They are not broadband total SPL, A-weighted SPL, or a psychoacoustic loudness estimate. A future renderer/analysis stage must account for bandwidth, windowing and aggregation before interpreting a total sound level.

Example command: `./build/ptm_acoustic_report profiles/generic-induction.json acoustic-spectrum.csv acoustic-sweep.csv`.

## 6. Deterministic sweeps and CI acceptance

The report tool uses fixed speed and notch lists and enumerates induction/PMSM plus the five supported PWM modes. It uses no random sampling and emits rows in stable nested-loop order. The regression test checks repeatability, reflection/direct-only behavior, coordinate validation, CSV headers and non-empty sweep output. CI builds and runs the acoustic report on Ubuntu and Windows, then publishes the executable and generated CSV reports as artifacts.

## Assumptions and limitations

All cabin dimensions, source/listener coordinates and reflection coefficients are generic defaults, not measured vehicle data. The acoustic source amplitudes and structural transfer parameters remain generic placeholders unless replaced by validated inputs with provenance. The current spectral model is not an audio waveform generator; PCM/WAV and real-time playback remain Phase 3.