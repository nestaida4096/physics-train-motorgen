# Phase 3 — Stage 3 reference: master controller and vehicle motion

## Control model

The live vehicle control interface accepts 15 master-controller positions:
- EB: emergency brake.
- B8 through B1: eight service-brake demand levels.
- N: neutral / coast.
- P1 through P5: five traction demand levels.

The command parser rejects direct speed= and accel= assignments. Vehicle speed and acceleration are state outputs from the motion integrator, not operator-set values. A service-brake-to-power transition requires an intermediate N position. EB is latched: only N can reset it, and traction cannot be selected before that reset.

## Vehicle force balance

m_eff = mass_kg * rotating_mass_factor
F_resistance = A + B*v + C*v^2
a = (F_traction - F_electric_brake - F_mechanical_brake - F_resistance) / m_eff
v_next = max(0, v + a*dt)

Traction force is limited by the motor rated-torque / constant-power envelope, gear ratio, drive efficiency, motor count, configured maximum tractive force and a generic adhesion ceiling. Service braking is split into an estimated electric-braking component and a mechanical residual. Emergency braking uses the separate emergency-brake force limit. At zero speed, the model prevents reverse motion.

The integrator uses semi-implicit Euler stepping with a bounded time step (0 < dt <= 1 s). Speed is bounded at 150 m/s as a numerical safety guard.

## Profile parameters

| Parameter | Generic assumed value | Meaning |
|---|---:|---|
| mass_kg | 200000 | Train mass |
| rotating_mass_factor | 1.06 | Effective-mass allowance |
| motor_count | 4 | Driven motors represented |
| drive_efficiency | 0.92 | Gear/drive efficiency |
| max_tractive_force_n | 180000 | Tractive-force cap |
| max_service_brake_force_n | 160000 | Maximum service-brake force |
| max_emergency_brake_force_n | 260000 | Emergency-brake force |
| davis_a_n | 2500 | Constant running-resistance term |
| davis_b_n_per_mps | 80 | Linear speed term |
| davis_c_n_per_mps2 | 12 | Quadratic speed term |

All values in the generic profile are software-development assumptions, not measured data for a specific vehicle. They must be replaced and calibrated before vehicle-specific performance claims.

## Live playback

The ptm_live_play producer advances the vehicle model once per 10 ms audio block, then evaluates the electrical/acoustic operating point from the resulting motion state.

Example input:

```text
master=P3
master=N
master=B4
master=EB
```

The PWM schedule remains automatically selected from motor electrical frequency. PWM overrides remain available separately for controlled diagnostics.

## Validation

The vehicle-dynamics regression test covers all five power notches and all eight service-brake notches with monotonic force response, traction from rest and force limits, neutral coasting under Davis resistance, service braking and electric/mechanical brake force, emergency braking, no negative speed at standstill, invalid time steps and initial speeds, and deterministic repeated integration. Live-control tests cover the neutral-reset interlock and emergency-brake latch.

This is a first longitudinal dynamics slice. It does not yet model multiple cars, coupler forces, grade/curve resistance, wheel slip control, adhesion variation, brake build-up delay, pneumatic pressure propagation, regenerative power limits, motor thermal limits, or detailed traction inverter current control.
