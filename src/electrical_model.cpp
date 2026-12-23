#include "ptm/electrical_model.hpp"
#include "ptm/profile.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace ptm {
namespace {
double triangle_carrier(double time, double frequency) {
    const double phase = time * frequency;
    const double fraction = phase - std::floor(phase);
    return 1.0 - 4.0 * std::abs(fraction - 0.5); // -1 .. +1
}
int quantize_three_level(double reference, double carrier) {
    if (reference >= 0.0) return reference >= carrier ? 1 : 0;
    return reference <= -carrier ? -1 : 0;
}
}

ElectricalModel::ElectricalModel(VehicleProfile profile) : profile_(std::move(profile)) {
    validate_profile(profile_);
}

ElectricalState ElectricalModel::evaluate(const OperatingPoint& in, double t) const {
    if (!std::isfinite(t) || t < 0.0) throw std::invalid_argument("time_seconds must be finite and non-negative");
    if (!std::isfinite(in.vehicle_speed_mps) || !std::isfinite(in.acceleration_mps2) ||
        !std::isfinite(in.notch) || in.notch < 0.0 || in.notch > 1.0)
        throw std::invalid_argument("invalid operating point");

    const double wheel_rpm = std::abs(in.vehicle_speed_mps) /
        (std::numbers::pi * profile_.wheel_diameter_m) * 60.0;
    const double motor_rpm = wheel_rpm * profile_.gear_ratio;
    const double f = motor_rpm * static_cast<double>(profile_.motor.pole_pairs) / 60.0;
    const double demand = in.mode == OperatingMode::Coast ? 0.0 : in.notch;
    const double torque_sign = in.mode == OperatingMode::ElectricBraking ? -1.0 : 1.0;
    const double modulation = std::clamp(demand, 0.0, 1.0);
    const double phase_peak = profile_.inverter.dc_link_voltage_v * modulation / 2.0;
    const double angle = 2.0 * std::numbers::pi * f * t;
    const double fundamental_phase_rms = phase_peak / std::sqrt(2.0);
    const double current = demand * profile_.motor.rated_power_w /
        (std::sqrt(3.0) * profile_.motor.rated_voltage_v);
    const double rated_torque = profile_.motor.rated_power_w /
        (2.0 * std::numbers::pi * 1500.0 / 60.0);
    const double torque = torque_sign * rated_torque * demand;

    std::array<double, 3> reference{
        modulation * std::sin(angle),
        modulation * std::sin(angle - 2.0 * std::numbers::pi / 3.0),
        modulation * std::sin(angle + 2.0 * std::numbers::pi / 3.0)
    };
    const double carrier = triangle_carrier(t, profile_.inverter.carrier_frequency_hz);
    std::array<int, 3> switches{};
    std::array<double, 3> poles{};
    for (std::size_t i = 0; i < 3; ++i) {
        if (profile_.inverter.levels == 2) {
            switches[i] = reference[i] >= carrier ? 1 : -1;
            poles[i] = static_cast<double>(switches[i]) * profile_.inverter.dc_link_voltage_v / 2.0;
        } else {
            switches[i] = quantize_three_level(reference[i], carrier);
            poles[i] = static_cast<double>(switches[i]) * profile_.inverter.dc_link_voltage_v / 2.0;
        }
    }
    const double common_mode = (poles[0] + poles[1] + poles[2]) / 3.0;
    for (double& pole : poles) pole -= common_mode;

    ElectricalState out;
    out.electrical_frequency_hz = f;
    out.fundamental_line_voltage_rms_v = std::sqrt(3.0) * fundamental_phase_rms;
    out.synchronous_speed_rad_s = 2.0 * std::numbers::pi * f /
        static_cast<double>(profile_.motor.pole_pairs);
    out.estimated_current_rms_a = current;
    out.estimated_torque_nm = torque;
    out.phase_voltage_v = poles;
    out.phase_switch_state = switches;
    return out;
}
}
