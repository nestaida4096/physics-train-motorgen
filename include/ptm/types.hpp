#pragma once
#include <array>
#include <string>
namespace ptm {
enum class OperatingMode { Coast, Motoring, ElectricBraking };
enum class MotorType { Induction, Pmsm };
enum class PwmMode { Sinusoidal, Asynchronous, Synchronous, Overmodulation, OnePulse };
struct OperatingPoint { double vehicle_speed_mps{0}; double acceleration_mps2{0}; double notch{0}; OperatingMode mode{OperatingMode::Coast}; };
struct InverterConfig { int levels{2}; double dc_link_voltage_v{1500}; double carrier_frequency_hz{900}; PwmMode pwm_mode{PwmMode::Asynchronous}; };
struct MotorConfig {
 MotorType type{MotorType::Induction}; int pole_pairs{2}; double rated_power_w{180000}; double rated_voltage_v{1100}; double rated_frequency_hz{50.0};
 double stator_resistance_ohm{0.08}; double rotor_resistance_ohm{0.06};
 double stator_leakage_inductance_h{0.00035}; double rotor_leakage_inductance_h{0.00035};
 double magnetizing_inductance_h{0.012}; double d_axis_inductance_h{0.004}; double q_axis_inductance_h{0.004};
 double magnet_flux_wb{0.8}; double rated_slip{0.035}; double rated_current_a{120};
};
struct VehicleProfile {
 std::string name{"Generic test vehicle"};
 double wheel_diameter_m{0.86};
 double gear_ratio{6};
 double mass_kg{200000};
 double rotating_mass_factor{1.06};
 int motor_count{4};
 double drive_efficiency{0.92};
 double max_tractive_force_n{180000};
 double max_service_brake_force_n{160000};
 double max_emergency_brake_force_n{260000};
 double davis_a_n{2500};
 double davis_b_n_per_mps{80};
 double davis_c_n_per_mps2{12};
 InverterConfig inverter;
 MotorConfig motor;
};
struct ElectricalState {
 double electrical_frequency_hz{0}; double fundamental_line_voltage_rms_v{0}; double synchronous_speed_rad_s{0};
 double estimated_torque_nm{0}; double estimated_current_rms_a{0}; double estimated_slip{0};
 double d_axis_current_a{0}; double q_axis_current_a{0}; double stator_flux_wb{0};
 std::array<double,3> phase_voltage_v{0,0,0}; std::array<int,3> phase_switch_state{0,0,0};
};
}