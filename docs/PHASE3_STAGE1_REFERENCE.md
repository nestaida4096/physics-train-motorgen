# Phase 3 — Stage 1 reference: offline PCM and WAV

## Signal path

Phase 2 provides discrete cabin spectral lines with left/right pressure amplitudes and phases. Stage 1 synthesizes each channel as a deterministic sum of sinusoidal components:

\[
p_c(t)=\sum_k A_{c,k}\sin(2\pi f_k t+\phi_{c,k})
\]

The renderer applies a configurable gain and linear fade-in/fade-out envelope, then quantizes to signed integer PCM. With clipping prevention enabled, one deterministic global gain scale keeps the rendered peak at or below the configured ceiling. This is peak protection, not a compressor or psychoacoustic loudness normalizer.

## Defaults

- 48,000 samples/s
- 2 channels (stereo)
- 24-bit signed PCM
- 2 seconds
- 10 ms fade-in, 20 ms fade-out
- 0.05 nominal gain and 0.95 peak ceiling
- Clipping prevention enabled

16-bit and 24-bit PCM are supported. WAV is written as RIFF/WAVE PCM, little-endian, without external audio dependencies.

## Command

`ptm_render_wav profiles/generic-induction.json train-motor.wav 2.0 48000`

Arguments after the profile are optional: output path, duration in seconds, sample rate in Hz. The tool reports frame count, peak, applied gain and clipped sample count.

## Scope and limitations

This first renderer turns the existing frequency-domain spectral lines into a playable additive-synthesis approximation. It does not yet create a continuous physical simulation, model broadband turbulence/mechanical noise, or establish perceptual/vehicle calibration. It is an offline renderer only; real-time device playback, callback constraints and streaming buffers are Stage 2.
