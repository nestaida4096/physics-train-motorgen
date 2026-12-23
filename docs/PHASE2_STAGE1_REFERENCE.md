# Phase 2 — Stage 1 reference (items 1–3)

## 1. Electromagnetic force spectrum

The initial implementation has been expanded from a single twice-electrical-frequency component to configurable electrical force orders, stator-slot and rotor-bar pass components, and carrier harmonics with electrical sidebands. The current order amplitudes are deliberately simple decay/ratio assumptions. They are not a substitute for a winding-function model, air-gap field solution, or inverter switching-spectrum derivation.

The lumped Maxwell pressure remains
\[
p_m = \frac{B^2}{2\mu_0},\qquad F_m=p_m A_{eff}.
\]
The current conversion from the Phase 1 flux proxy to effective flux density is a software model assumption. Spatial distribution and circumferential force order are not resolved.

## 2. Auxiliary mechanical sources

The source model now emits separate gear-mesh, bearing-characteristic, and cooling-fan blade-pass lines. Their frequencies are computed from estimated motor shaft frequency and explicit configurable ratios/orders. Their amplitudes are currently ratios of the lumped Maxwell force proxy, only to provide deterministic source injection and testable signal paths. They are not physically calibrated force estimates. A future refinement should give each source its own physically dimensional force/torque/acoustic source model and operating-state dependencies.

## 3. Transfer-function data interface

Each of motor, bogie, body, and cabin stages accepts an optional ordered frequency response table with frequency (Hz), magnitude (linear), and phase (radians). The model linearly interpolates between points and clamps to endpoint values outside the supplied band. Curves are multiplicative with the generic modal response. Measured data must be accompanied by a non-empty provenance string; synthetic or generic curves must not be marked measured.

The interface enables importing identified FRFs, but does not itself establish that any supplied curve is measured or accurate. The repository currently contains no vehicle-measured FRF dataset. A provenance label is metadata and must be checked against the actual acquisition record by the dataset maintainer.

## Validation

Tests cover source-kind presence, finite positive frequencies, Maxwell flux-squared scaling, modal damping, transfer magnitude/phase interpolation, provenance enforcement, monotonic frequency-grid validation, and deterministic output. The default source ratios and modal/transfer parameters remain generic placeholders.
