#include "ptm/electrical_model.hpp"
#include "ptm/profile.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace ptm {
namespace {
using C = std::complex<double>;

double triangle01(double time, double frequency) {
    const double phase = time * frequency - std::floor(time * frequency);
    return phase < 0.5 ? 2.0 * phase : 2.0 - 2.0 * phase;
}

int switching_state(double reference, double carrier, int levels) {
    if (levels == 2) return reference >= (2.0 * carrier - 1.0) ? 1 : -1;
    if (std::abs(reference) < carrier) return 0;
    return reference >= 0.0 ? 1 : -1;
}

bool valid_mode(OperatingMode mode) {
    return mode == OperatingMode::Coast || mode == OperatingMode::Motoring ||
           mode == OperatingMode::ElectricBraking;
}
}

ElectricalModel::ElectricalModel(VehicleProfile profile) : profile_(std::move(profile)) {
    validate_profile(profile_);
}

ElectricalState ElectricalModel::evaluate(const OperatingPoint& in, double t) const {
    if (!std::isfinite(t) || t < 0.0 || !std::isfinite(in.vehicle_speed_mps) ||
        !std::isfinite(in.acceleration_mps2) || !std::isfinite(in.notch) ||
        in.notch < 0.0 || in.notch > 1.0 || !valid_mode(in.mode)) {
        throw std::invalid_argument("invalid operating point: require finite speed/acceleration, notch in [0,1], valid mode, and time >= 0");
    }

    const auto& m = profile_.motor;
    const double pole_pairs = static_cast<double>(m.pole_pairs);
    const double projected_speed = std::abs(in.vehicle_speed_mps + in.acceleration_mps2 * t);
    const double wheel_angular_speed = projected_speed * 2.0 / profile_.wheel_diameter_m;
    const double rotor_mechanical_rad_s = wheel_angular_speed * profile_.gear_ratio;
    const double rotor_electrical_hz = rotor_mechanical_rad_s * pole_pairs / (2.0 * std::numbers::pi);
    const double demand = in.mode == OperatingMode::Coast ? 0.0 : in.notch;
    const double direction = in.mode == OperatingMode::ElectricBraking ? -1.0 : 1.0;

    double slip = 0.0;
    double electrical_hz = rotor_electrical_hz;
    if (m.type == MotorType::Induction && demand > 0.0) {
        slip = std::clamp(m.rated_slip * demand, 0.0005, 0.25);
        electrical_hz = rotor_electrical_hz / (1.0 - slip);
    }
    const double omega_e = 2.0 * std::numbers::pi * electrical_hz;
    const double omega_sync = omega_e / pole_pairs;
    const double dc = profile_.inverter.dc_link_voltage_v;
    const double rated_phase_voltage = m.rated_voltage_v / std::sqrt(3.0);
    const double inverter_phase_voltage_limit = dc / (2.0 * std::sqrt(2.0));
    // Induction motors require V/f control: holding a fixed voltage while the
    // electrical frequency approaches zero over-fluxes the motor at low speed.
    // Above base frequency, voltage is limited and field weakening is expected.
    const double vf_ratio = m.type == MotorType::Induction
        ? std::clamp(electrical_hz / m.rated_frequency_hz, 0.0, 1.0)
        : 1.0;
    const double phase_voltage = std::min(rated_phase_voltage, inverter_phase_voltage_limit) *
                                 vf_ratio * demand;

    double torque = 0.0, current = 0.0, id = 0.0, iq = 0.0, flux = 0.0;
    if (demand > 0.0 && electrical_hz > 1e-5) {
        if (m.type == MotorType::Induction) {
            const double x1 = omega_e * m.stator_leakage_inductance_h;
            const double xm = omega_e * m.magnetizing_inductance_h;
            const double x2 = omega_e * m.rotor_leakage_inductance_h;
            const C z1(m.stator_resistance_ohm, x1);
            const C zm(0.0, xm);
            const C zr(m.rotor_resistance_ohm / slip, x2);
            const C zth = z1 * zm / (z1 + zm);
            const C vth = phase_voltage * zm / (z1 + zm);
            const double rth = zth.real(), xth = zth.imag();
            const double r2 = m.rotor_resistance_ohm / slip;
            const double denominator = (rth + r2) * (rth + r2) + (xth + x2) * (xth + x2);
            torque = 3.0 * std::norm(vth) * r2 /
                     std::max(omega_sync * denominator, 1e-12);
            const C parallel = zm * zr / (zm + zr);
            current = std::abs(phase_voltage / (z1 + parallel));
            flux = std::abs(phase_voltage / (omega_e + 1e-12)) * std::sqrt(2.0);
        } else {
            const double rated_angular_speed = 2.0 * std::numbers::pi * 1500.0 / 60.0;
            const double target_torque = m.rated_power_w / rated_angular_speed * demand;
            id = 0.0;
            iq = std::clamp(direction * target_torque /
                            std::max(1.5 * pole_pairs * m.magnet_flux_wb, 1e-9),
                            -m.rated_current_a, m.rated_current_a);
            const double voltage_limit = m.rated_voltage_v / std::sqrt(3.0);
            for (int iteration = 0; iteration < 8; ++iteration) {
                const double vd = m.stator_resistance_ohm * id -
                                  omega_e * m.q_axis_inductance_h * iq;
                const double vq = m.stator_resistance_ohm * iq +
                                  omega_e * (m.d_axis_inductance_h * id + m.magnet_flux_wb);
                const double magnitude = std::hypot(vd, vq);
                if (magnitude <= voltage_limit || magnitude < 1e-9) break;
                const double scale = voltage_limit / magnitude;
                id *= scale;
                iq *= scale;
            }
            torque = 1.5 * pole_pairs *
                     (m.magnet_flux_wb * iq + (m.d_axis_inductance_h - m.q_axis_inductance_h) * id * iq);
            current = std::hypot(id, iq);
            flux = std::hypot(m.magnet_flux_wb + m.d_axis_inductance_h * id,
                              m.q_axis_inductance_h * iq);
        }
    }
    if (m.type == MotorType::Induction) torque *= direction;

    std::array<double, 3> references{};
    const double angle = omega_e * t;
    for (std::size_t phase = 0; phase < references.size(); ++phase) {
        const double offset = phase == 0 ? 0.0 :
                              (phase == 1 ? -2.0 : 2.0) * std::numbers::pi / 3.0;
        double reference = demand * std::sin(angle + offset);
        if (profile_.inverter.pwm_mode == PwmMode::Overmodulation)
            reference = std::clamp(1.20 * reference, -1.0, 1.0);
        if (profile_.inverter.pwm_mode == PwmMode::OnePulse)
            reference = demand * (std::sin(angle + offset) >= 0.0 ? 1.0 : -1.0);
        references[phase] = reference;
    }

    double carrier = triangle01(t, profile_.inverter.carrier_frequency_hz);
    if (profile_.inverter.pwm_mode == PwmMode::Synchronous) {
        const double pulse_ratio = std::max(1.0, std::round(
            profile_.inverter.carrier_frequency_hz / std::max(electrical_hz, 1.0)));
        carrier = triangle01(t, electrical_hz * pulse_ratio);
    }

    std::array<int, 3> switching{};
    std::array<double, 3> pole_voltage{};
    for (std::size_t phase = 0; phase < references.size(); ++phase) {
        if (profile_.inverter.pwm_mode == PwmMode::Sinusoidal) {
            switching[phase] = 0; // averaged-voltage mode has no discrete switching events
            pole_voltage[phase] = references[phase] * dc / 2.0;
        } else if (profile_.inverter.pwm_mode == PwmMode::OnePulse) {
            switching[phase] = references[phase] >= 0.0 ? 1 : -1;
            pole_voltage[phase] = static_cast<double>(switching[phase]) * dc / 2.0;
        } else {
            switching[phase] = switching_state(references[phase], carrier, profile_.inverter.levels);
            pole_voltage[phase] = static_cast<double>(switching[phase]) * dc / 2.0;
        }
    }
    const double common_mode = (pole_voltage[0] + pole_voltage[1] + pole_voltage[2]) / 3.0;
    for (double& voltage : pole_voltage) voltage -= common_mode;

    ElectricalState out;
    out.electrical_frequency_hz = electrical_hz;
    out.fundamental_line_voltage_rms_v = std::sqrt(3.0) * phase_voltage;
    out.synchronous_speed_rad_s = omega_sync;
    out.estimated_torque_nm = torque;
    out.estimated_current_rms_a = current;
    out.estimated_slip = slip;
    out.d_axis_current_a = id;
    out.q_axis_current_a = iq;
    out.stator_flux_wb = flux;
    out.phase_voltage_v = pole_voltage;
    out.phase_switch_state = switching;
    return out;
}

std::vector<SimulationSample> ElectricalModel::simulate(
    const OperatingPoint& input, double duration, double sample_period) const {
    if (!std::isfinite(duration) || !std::isfinite(sample_period) ||
        duration < 0.0 || sample_period <= 0.0) {
        throw std::invalid_argument("simulation duration must be >= 0 and sample period must be finite and > 0");
    }
    const double count_value = std::floor(duration / sample_period) + 1.0;
    if (!std::isfinite(count_value) || count_value > 10'000'000.0)
        throw std::length_error("simulation exceeds 10000000 samples; increase sample period or reduce duration");
    const auto count = static_cast<std::size_t>(count_value);
    std::vector<SimulationSample> samples;
    samples.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const double time = static_cast<double>(i) * sample_period;
        samples.push_back({time, evaluate(input, time)});
    }
    return samples;
}
}
