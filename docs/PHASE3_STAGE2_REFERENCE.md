# Phase 3 — Stage 2 reference: real-time audio

## Architecture

The producer side runs outside the audio callback. It converts the offline PCM result into normalized float stereo frames and writes them into a fixed-capacity single-producer/single-consumer (SPSC) ring buffer. A producer-side linear stereo crossfade helper blends old-state and new-state blocks representing the same time interval. This avoids temporal duplication and is intended for parameter transitions. It is kept outside the device callback. The miniaudio device callback is the sole consumer and only copies available frames into the output buffer, zero-filling any shortage.

The ring uses power-of-two storage and monotonic read/write indices. Producer writes publish with release ordering; consumer reads with acquire ordering. The callback does not allocate memory, block, log, or acquire a mutex. Counters for dropped producer frames (overrun) and inserted silent frames (underrun) use relaxed atomic increments. The producer explicitly marks end-of-stream after publishing the final frame; zero-fill after that marker is normal playback completion and is not counted as an underrun. Zero-fill before the marker remains an underrun. The device adapter also reports callback count and maximum callback duration in nanoseconds; timing is sampled with a monotonic clock and updated through a lock-free atomic maximum.

## Device backend

Miniaudio 0.11.22 provides platform device backends (WASAPI on Windows, ALSA/PulseAudio/JACK where available on Linux, and other supported native backends). Device initialization occurs on the control thread. Hosted CI builds and tests the backend-independent ring path but does not open a physical device.

## Playback command

`ptm_realtime_play profiles/generic-induction.json [duration_seconds] [sample_rate_hz]`

The command renders a deterministic PCM buffer, pre-fills the ring, starts the default playback device, feeds remaining frames from the producer thread, then marks end-of-stream, drains and stops the device. It reports underrun/overrun counts, callback count and maximum callback duration. On a machine without a supported audio device, initialization returns a diagnostic error; no silent fallback is claimed.

## Real-time constraints and limits

- Exactly one producer and one consumer are supported by the SPSC ring.
- The device callback performs bounded copies and zero-fill only.
- The producer may wait outside the callback when the ring is full.
- Physical playback quality and latency depend on the host device, driver and backend.
- Headless CI cannot establish audible output, device selection or real-world latency. Those require manual testing on Windows and Linux hardware.
