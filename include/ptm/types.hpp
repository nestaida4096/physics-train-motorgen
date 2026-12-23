#pragma once
#include <array>
#include <string>

namespace ptm {
enum class OperatingMode { Coast, Motoring, ElectricBraking };
enum class MotorType { Induction, Pmsm };
enum class PwmMode { Sinusoidal, Asynchronous, Synchronous, Overmodulation, OnePulse };

struct OperatingPoint {
    double vehicle_speed_mps{0.0};
    double acceleration_mps2{0.0};
    double notch{0.0};
    OperatingMode mode{OperatingMode::Coast};
};
struct InverterConfig {
    int levels{2};
    double dc_link_voltage_v{1500.0};
    double carrier_frequency_hz{900.0};
    int pole_pairs{2};
    PwmMode pwm_mode{PwmMode::Asynchronous};
};
struct MotorConfig {
    MotorType type{MotorType::Induction};
    int pole_pairs{2};
    double rated_power_w{180000.0};
    double rated_voltage_v{1100.0};
    double stator_resistance_ohm{0.08};
    double inductance_h{0.004};
    double rated_flux_wb{0.8};
};
struct VehicleProfile {
    std::string name{"Generic test vehicle"};
    double wheel_diameter_m{0.86};
    double gear_ratio{6.0};
    InverterConfig inverter;
    MotorConfig motor;
};
struct ElectricalState {
    double electrical_frequency_hz{0.0};
    double fundamental_line_voltage_rms_v{0.0};
    double synchronous_speed_rad_s{0.0};
    double estimated_torque_nm{0.0};
    double estimated_current_rms_a{0.0};
    std::array<double, 3> phase_voltage_v{0.0, 0.0, 0.0};
    std::array<int, 3> phase_switch_state{0, 0, 0};
};
}
