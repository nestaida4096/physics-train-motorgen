# Phase 1 analytical reference points

These fixed points are regression references independently evaluated from the closed-form equations below, rather than values read back from the C++ implementation. They verify algebra, units and sign conventions at two operating points per motor family. They are not measured-vehicle calibration data and do not establish accuracy over the full operating envelope.

## Shared operating point

Default `VehicleProfile`, speed 20 m/s, notch 0.5, motoring, time 0.0001 s. Wheel diameter 0.86 m, gear ratio 6, two pole pairs, DC link 1500 V, rated motor voltage 1100 V.

Rotor electrical frequency:
`f_r = (v * 2 / D * G) * p / (2*pi) = 88.83066591175553 Hz`.

For the induction motor, slip is `s = rated_slip * notch = 0.0175`, and stator frequency is `f_s = f_r/(1-s) = 90.41289151323718 Hz`. The applied phase RMS voltage is `min(Vrated/sqrt(3), Vdc/(2*sqrt(2))*notch) = 265.1650429449553 V`.

## Induction motor reference

Using the per-phase Thevenin equivalent:
- `Z1 = Rs + j*w*Lls`
- `Zm = j*w*Lm`
- `Zth = Z1*Zm/(Z1+Zm)`
- `Vth = Vphase*Zm/(Z1+Zm)`
- `R2s = Rr/s`
- `T = 3*|Vth|^2*(R2/s) / (w_sync*((Rth+R2/s)^2+(Xth+X2)^2))`
- `I1 = |Vphase/(Z1 + (Zm*(R2/s+j*X2))/(Zm+R2/s+j*X2))|`
- The current implementation's simplified flux proxy is `sqrt(2)*Vphase/w`.

Independent reference outputs:
| Quantity | Reference | Test tolerance |
|---|---:|---:|
| Torque | 193.3225237602146 N m | 1e-6 N m |
| Stator current | 83.69587620811632 A RMS | 1e-6 A |
| Flux proxy | 0.6601171875 Wb | 1e-9 Wb |\n\nA second induction point (40 m/s, notch 0.7) checks torque 238.75810725911145 N m, current 142.42758591146986 A RMS, and flux proxy 0.45878984375 Wb with tolerances 1e-6, 1e-6, and 1e-9 respectively.

## PMSM reference

For the default PMSM parameters at the same point, the unsaturated torque demand is clipped by rated current to `iq=120 A`, with `id=0`. The voltage magnitude remains below `Vrated/sqrt(3)`, so the voltage-limiting loop does not scale the current.
- `T = 1.5*p*psi_f*iq = 288 N m`
- `I = sqrt(id^2+iq^2) = 120 A`
- `psi = sqrt((psi_f+Ld*id)^2+(Lq*iq)^2) = 0.9329523031752481 Wb`

Test tolerances are 1e-9 in the displayed units. A second PMSM point (10 m/s, notch 0.2) checks torque 229.1831180523293 N m, current 95.49296585513719 A RMS, and flux 0.8865114237532229 Wb, with tolerances 1e-6, 1e-6, and 1e-9 respectively.

## Interpretation and limitations

The induction reference is a steady-state per-phase equivalent-circuit calculation. Its flux output is a voltage/frequency proxy, not a rotor-flux state solution. The PMSM reference is a steady-state dq calculation with a simplified current and voltage limiter. These checks are independent fixed-point arithmetic references, not comparisons to FEM, an independently maintained motor solver, or measured traction-motor data. Broader calibration, saturation, thermal effects, transient flux, inverter dead-time/device drops and detailed control dynamics remain outside Phase 1.

## PWM spectral reference

A coherent 100 Hz PMSM electrical operating point is sampled at 20 kHz for 2000 samples (0.1 s minus one sample interval). The DC link is 1500 V and notch is 0.8. The phase voltage is transformed to the model's phase-neutral output before DFT.

| Mode | Fundamental peak reference | Automated tolerance / check |
|---|---:|---|
| Sinusoidal averaged | 600 V | ±1 V |
| Asynchronous | approximately 604 V | 540–660 V; carrier component at 900 Hz must be present |
| Synchronous (9 pulses per electrical period) | approximately 604 V | 540–660 V; carrier component at 900 Hz must be present |
| Overmodulation (reference index 0.96, below hard clipping) | approximately 713 V | 690–735 V |
| One-pulse | approximately 952 V | ±5 V; fifth harmonic / fundamental ratio 0.20 ±0.01 |

These references are discrete-time DFT regressions for the implemented idealized two-level switching abstraction. They are not semiconductor-level waveform certification or measured inverter data. Three-level neutral-point behavior, dead time and device drops remain out of scope.
