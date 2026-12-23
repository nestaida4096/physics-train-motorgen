#include "ptm/electrical_model.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace ptm {
ElectricalModel::ElectricalModel(VehicleProfile profile) : profile_(std::move(profile)) {
    validate_profile(profile_);
}

ElectricalState ElectricalModel::evaluate(const OperatingPoint& in, double t) const {
    if (!std::isfinite(t) || t < 0.0) throw std::invalid_argument("time_seconds must be finite and non-negative");
    if (!std::isfinite(in.vehicle_speed_mps) || !std::isfinite(in.notch) ||
        in.notch < 0.0 || in.notch > 1.0) throw std::invalid_argument("invalid operating point");

    const double wheel_rpm = std::abs(in.vehicle_speed_mps) /
        (std::numbers::pi * profile_.wheel_diameter_m) * 60.0;
    const double motor_rpm = wheel_rpm * profile_.gear_ratio;
    const double f = motor_rpm * profile_.motor.pole_pairs / 60.0;
    const double sign = in.mode == OperatingMode::ElectricBraking ? -1.0 : 1.0;
    const double demand = in.mode == OperatingMode::Coast ? 0.0 : in.notch;
    const double modulation = std::min(1.0, demand);
    const double phase_peak = profile_.inverter.dc_link_voltage_v * modulation / 2.0;
    const double phase_rms = phase_peak / std::sqrt(2.0);
    const double angle = 2.0 * std::numbers::pi * f * t;
    const double current = demand * profile_.motor.rated_power_w /
        std::max(1.0, std::sqrt(3.0) * profile_.motor.rated_voltage_v);
    const double torque = profile_.motor.type == MotorType::Pmsm
        ? 1.5 * static_cast<double>(profile_.motor.pole_pairs) * profile_.motor.rated_flux_wb * current
        : profile_.motor.rated_power_w / std::max(1.0, motor_rpm * 2.0 * std::numbers::pi / 60.0) * demand;

    ElectricalState out;
    out.electrical_frequency_hz = f;
    out.fundamental_line_voltage_rms_v = std::sqrt(3.0) * phase_rms;
    out.synchronous_speed_rad_s = 2.0 * std::numbers::pi * f / static_cast<double>(profile_.motor.pole_pairs);
    out.estimated_current_rms_a = current;
    out.estimated_torque_nm = sign * torque;
    out.phase_voltage_v = {phase_peak * std::sin(angle),
        phase_peak * std::sin(angle - 2.0 * std::numbers::pi / 3.0),
        phase_peak * std::sin(angle + 2.0 * std::numbers::pi / 3.0)};
    return out;
}
}
