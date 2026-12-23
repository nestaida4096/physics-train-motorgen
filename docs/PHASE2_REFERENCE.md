# Phase 2 reference: electromagnetic excitation and cabin spectrum

## Maxwell-stress approximation

The first implementation uses the magnetic pressure approximation

\[
p_m = \frac{B^2}{2\mu_0}, \qquad F_m = p_m A_{eff}
\]

where \(B\) is an effective RMS-equivalent air-gap flux-density estimate,
\(\mu_0 = 4\pi\times10^{-7}\,\mathrm{H/m}\), and \(A_{eff}\) is the
configured effective air-gap area. The implementation currently estimates
\(B = \Phi/(\sqrt{2}A_{eff})\) from the Phase 1 stator-flux proxy \(\Phi\).
This conversion is a lumped assumption, not a solved spatial field. Under this
assumption, force scales quadratically with flux; the regression test checks
that doubling flux multiplies force by four.

The force spectrum currently contains:
- A component at twice the electrical frequency.
- Simplified lower/upper carrier sidebands at \(f_c \mp 2f_e\), where valid.
- A single carrier component when the twice-electrical-frequency offset is zero.

These are representative excitation lines, not a complete PWM/slot harmonic
decomposition. Spatial orders and slot-pass components are not yet implemented.

## Modal transfer stages

For each configured mode, the dimensionless single-degree-of-freedom
magnification is

\[
M(f) = \frac{1}{\sqrt{(1-r^2)^2 + (2\zeta r)^2}},
\qquad r=\frac{f}{f_n}
\]

The stage response is the stage's static gain multiplied by one plus the sum
of configured modal gains times \(M(f)\). The chain is:

1. Force (N) to motor displacement (m), using m/N.
2. Motor to bogie displacement, using a dimensionless gain.
3. Bogie to body displacement, using a dimensionless gain.
4. Body displacement to cabin pressure (Pa), using Pa/m.

Each stage has its own modal list. The model exposes each intermediate response
so that later identification and validation can target individual paths.

## Stereo listener representation

The initial stereo model applies separate nonnegative left/right gains and
frequency-dependent phase shifts from listener delays:

\[
\phi_{L,R}(f) = -2\pi f\,\tau_{L,R}
\]

This captures only a simple interaural delay/gain distinction. It does not
represent head-related transfer functions, reflections, seat/occupant scattering,
or a geometrically resolved cabin sound field.

## Validation and limitations

Tests cover:
- Maxwell force nonnegativity and fourfold force increase when flux doubles.
- Resonant amplification at a configured natural frequency.
- Lower resonant response when damping is increased.
- Independent stage composition, finite output, and deterministic evaluation.
- Left/right gain and phase-delay behavior.
- Rejection of invalid modal damping and gains.

No measured vehicle transfer functions or calibrated motor geometry are included.
The parameters in the default `AcousticConfig` are software bring-up values,
not measurements. The output is a spectral representation and cannot yet be
played as audio. Phase 2 remains in progress until the remaining work in the
roadmap and Issue #2 is completed.


## Stage 2 additions

The Stage 2 cabin room model uses direct plus six first-order image-source paths and combines their pressure contributions as complex phasors. Listener geometry is configurable and produces distinct left/right ear responses. The report utility exports spectral-line SPL and deterministic operating-point sweeps. Refer to [PHASE2_STAGE2_REFERENCE.md](PHASE2_STAGE2_REFERENCE.md) for equations and limitations.
