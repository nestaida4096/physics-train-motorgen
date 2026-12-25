#include "ptm/acoustic_model.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <numbers>
#include <limits>
#include <stdexcept>
#include <utility>

namespace ptm {
namespace {
constexpr double mu0 = 4.0 * std::numbers::pi * 1.0e-7;
constexpr double reference_pressure_pa = 20.0e-6;

void validate_modes(const std::vector<StructuralMode>& modes, const char* stage) {
    for (const auto& mode : modes) {
        if (!std::isfinite(mode.natural_frequency_hz) || mode.natural_frequency_hz <= 0.0 ||
            !std::isfinite(mode.damping_ratio) || mode.damping_ratio <= 0.0 ||
            mode.damping_ratio > 1.0 || !std::isfinite(mode.modal_gain) || mode.modal_gain < 0.0)
            throw std::invalid_argument(std::string("invalid ") + stage + " structural mode");
    }
}
void validate_transfer(const std::vector<TransferFunctionPoint>& points, const char* stage) {
    double previous = -1.0;
    for (const auto& point : points) {
        if (!std::isfinite(point.frequency_hz) || point.frequency_hz <= previous ||
            !std::isfinite(point.magnitude) || point.magnitude < 0.0 ||
            !std::isfinite(point.phase_rad))
            throw std::invalid_argument(std::string("invalid ") + stage + " transfer-function point");
        previous = point.frequency_hz;
    }
}
double modal_gain(double frequency, const std::vector<StructuralMode>& modes) {
    double response = 1.0;
    for (const auto& mode : modes) {
        const double ratio = frequency / mode.natural_frequency_hz;
        response += mode.modal_gain /
            std::hypot(1.0 - ratio * ratio, 2.0 * mode.damping_ratio * ratio);
    }
    return response;
}
std::pair<double,double> interpolate_transfer(double frequency,
    const std::vector<TransferFunctionPoint>& points) {
    if (points.empty()) return {1.0, 0.0};
    if (frequency <= points.front().frequency_hz)
        return {points.front().magnitude, points.front().phase_rad};
    if (frequency >= points.back().frequency_hz)
        return {points.back().magnitude, points.back().phase_rad};
    const auto upper = std::upper_bound(points.begin(), points.end(), frequency,
        [](double f, const TransferFunctionPoint& p) { return f < p.frequency_hz; });
    const auto lower = upper - 1;
    const double t = (frequency - lower->frequency_hz) /
                     (upper->frequency_hz - lower->frequency_hz);
    return {lower->magnitude + t * (upper->magnitude - lower->magnitude),
            lower->phase_rad + t * (upper->phase_rad - lower->phase_rad)};
}
bool finite_electrical(const ElectricalState& state) {
    return std::isfinite(state.electrical_frequency_hz) &&
           std::isfinite(state.stator_flux_wb) && std::isfinite(state.estimated_torque_nm);
}
double distance3(double ax, double ay, double az, double bx, double by, double bz) {
    return std::sqrt((ax-bx)*(ax-bx) + (ay-by)*(ay-by) + (az-bz)*(az-bz));
}
struct Reflection { double x, y, z, coefficient; };
std::pair<double,double> room_response(const AcousticConfig& c, double frequency,
                                      double listener_y, double direct_distance) {
    std::complex<double> sum{1.0, 0.0};
    if (c.include_first_order_reflections) {
        const Reflection images[] = {
            {-c.source_x_m, c.source_y_m, c.source_z_m, c.wall_pressure_reflection},
            {2.0*c.cabin_length_m-c.source_x_m, c.source_y_m, c.source_z_m, c.wall_pressure_reflection},
            {c.source_x_m, -c.source_y_m, c.source_z_m, c.wall_pressure_reflection},
            {c.source_x_m, 2.0*c.cabin_width_m-c.source_y_m, c.source_z_m, c.wall_pressure_reflection},
            {c.source_x_m, c.source_y_m, -c.source_z_m, c.floor_pressure_reflection},
            {c.source_x_m, c.source_y_m, 2.0*c.cabin_height_m-c.source_z_m, c.ceiling_pressure_reflection}
        };
        const double k = 2.0 * std::numbers::pi * frequency / c.sound_speed_mps;
        for (const auto& image : images) {
            const double path = distance3(image.x, image.y, image.z,
                                          c.listener_x_m, listener_y, c.listener_z_m);
            if (path <= 1.0e-9) continue;
            const double amplitude = image.coefficient * direct_distance / path;
            const double phase = -k * (path - direct_distance);
            sum += std::polar(amplitude, phase);
        }
    }
    return {std::abs(sum), std::arg(sum)};
}
double spl_db(double pressure) {
    return pressure > 0.0 ? 20.0 * std::log10(pressure / reference_pressure_pa) : -std::numeric_limits<double>::infinity();
}
}

AcousticModel::AcousticModel(AcousticConfig config) : config_(std::move(config)) {
    const double scalars[] = {config_.effective_airgap_area_m2, config_.pwm_force_ratio,
        config_.motor_static_m_per_n, config_.bogie_static_gain, config_.body_static_gain,
        config_.cabin_static_pa_per_m, config_.left_gain, config_.right_gain,
        config_.left_delay_seconds, config_.right_delay_seconds, config_.slot_pass_ratio,
        config_.pwm_harmonic_decay, config_.gear_mesh_force_ratio, config_.bearing_order,
        config_.bearing_force_ratio, config_.fan_speed_ratio, config_.fan_force_ratio,
        config_.cabin_length_m, config_.cabin_width_m, config_.cabin_height_m,
        config_.source_x_m, config_.source_y_m, config_.source_z_m,
        config_.listener_x_m, config_.listener_y_m, config_.listener_z_m,
        config_.ear_spacing_m, config_.wall_pressure_reflection, config_.floor_pressure_reflection,
        config_.ceiling_pressure_reflection, config_.sound_speed_mps};
    for (double value : scalars)
        if (!std::isfinite(value)) throw std::invalid_argument("acoustic configuration values must be finite");
    if (config_.effective_airgap_area_m2 <= 0.0 || config_.pwm_force_ratio < 0.0 ||
        config_.motor_static_m_per_n < 0.0 || config_.bogie_static_gain < 0.0 ||
        config_.body_static_gain < 0.0 || config_.cabin_static_pa_per_m < 0.0 ||
        config_.left_gain < 0.0 || config_.right_gain < 0.0 ||
        config_.left_delay_seconds < 0.0 || config_.right_delay_seconds < 0.0 ||
        config_.slot_pass_ratio < 0.0 || config_.pwm_harmonic_decay < 0.0 ||
        config_.pwm_harmonic_decay > 1.0 || config_.gear_mesh_force_ratio < 0.0 ||
        config_.bearing_order <= 0.0 || config_.bearing_force_ratio < 0.0 ||
        config_.fan_speed_ratio < 0.0 || config_.fan_force_ratio < 0.0 ||
        config_.stator_slot_count <= 0 || config_.rotor_bar_count <= 0 ||
        config_.gear_mesh_teeth <= 0 || config_.fan_blade_count <= 0 ||
        config_.cabin_length_m <= 0.0 || config_.cabin_width_m <= 0.0 ||
        config_.cabin_height_m <= 0.0 || config_.sound_speed_mps <= 0.0 ||
        config_.ear_spacing_m < 0.0 || config_.wall_pressure_reflection < 0.0 ||
        config_.wall_pressure_reflection > 1.0 || config_.floor_pressure_reflection < 0.0 ||
        config_.floor_pressure_reflection > 1.0 || config_.ceiling_pressure_reflection < 0.0 ||
        config_.ceiling_pressure_reflection > 1.0)
        throw std::invalid_argument("invalid acoustic source or cabin geometry parameters");
    auto inside = [](double x, double extent) { return x >= 0.0 && x <= extent; };
    if (!inside(config_.source_x_m, config_.cabin_length_m) ||
        !inside(config_.source_y_m, config_.cabin_width_m) ||
        !inside(config_.source_z_m, config_.cabin_height_m) ||
        !inside(config_.listener_x_m, config_.cabin_length_m) ||
        !inside(config_.listener_y_m, config_.cabin_width_m) ||
        !inside(config_.listener_z_m, config_.cabin_height_m) ||
        config_.listener_y_m - config_.ear_spacing_m/2.0 < 0.0 ||
        config_.listener_y_m + config_.ear_spacing_m/2.0 > config_.cabin_width_m)
        throw std::invalid_argument("source/listener coordinates must be inside the cabin");
    for (int order : config_.electromagnetic_force_orders)
        if (order <= 0) throw std::invalid_argument("electromagnetic force orders must be positive");
    for (int order : config_.pwm_carrier_orders)
        if (order <= 0) throw std::invalid_argument("PWM carrier orders must be positive");
    validate_modes(config_.motor_modes, "motor");
    validate_modes(config_.bogie_modes, "bogie");
    validate_modes(config_.body_modes, "body");
    validate_modes(config_.cabin_modes, "cabin");
    validate_transfer(config_.motor_transfer, "motor");
    validate_transfer(config_.bogie_transfer, "bogie");
    validate_transfer(config_.body_transfer, "body");
    validate_transfer(config_.cabin_transfer, "cabin");
    if (config_.transfer_data_is_measured && config_.transfer_data_provenance.empty())
        throw std::invalid_argument("measured transfer data requires provenance");
}

std::vector<CabinSpectralLine> AcousticModel::evaluate(
    const ElectricalState& electrical, const MotorConfig& motor, const InverterConfig& inverter) const {
    if (!finite_electrical(electrical) || electrical.electrical_frequency_hz < 0.0 ||
        electrical.stator_flux_wb < 0.0 || motor.pole_pairs <= 0 ||
        !std::isfinite(inverter.carrier_frequency_hz) || inverter.carrier_frequency_hz <= 0.0)
        throw std::invalid_argument("invalid electrical state or motor/inverter configuration");

    const double area = config_.effective_airgap_area_m2;
    const double flux_density_t = electrical.stator_flux_wb / (std::sqrt(2.0) * area);
    const double base_force_n = (flux_density_t * flux_density_t / (2.0 * mu0)) * area;
    if (!std::isfinite(base_force_n)) throw std::overflow_error("Maxwell-stress force overflow");

    struct Source { double frequency; double force; AcousticSourceKind kind; std::string label; };
    std::vector<Source> sources;
    const double fe = electrical.electrical_frequency_hz;
    const double shaft_hz = fe / static_cast<double>(motor.pole_pairs);
    auto add = [&](double f, double force, AcousticSourceKind kind, std::string label) {
        if (f > 0.0 && force > 0.0 && std::isfinite(f) && std::isfinite(force))
            sources.push_back({f, force, kind, std::move(label)});
    };

    for (int order : config_.electromagnetic_force_orders)
        add(static_cast<double>(order) * fe, base_force_n / static_cast<double>(order),
            AcousticSourceKind::Electromagnetic, "electromagnetic-order-" + std::to_string(order));
    if (fe > 0.0 && config_.slot_pass_ratio > 0.0) {
        add(static_cast<double>(config_.stator_slot_count) * shaft_hz,
            base_force_n * config_.slot_pass_ratio, AcousticSourceKind::Electromagnetic, "stator-slot-pass");
        add(static_cast<double>(config_.rotor_bar_count) * shaft_hz,
            base_force_n * config_.slot_pass_ratio * 0.7, AcousticSourceKind::Electromagnetic, "rotor-bar-pass");
    }
    // Switching-related acoustic lines depend on the inverter modulation strategy.
    // These are a compact spectral approximation, not a transistor-level PWM simulation.
    if (inverter.pwm_mode == PwmMode::Asynchronous ||
        inverter.pwm_mode == PwmMode::Synchronous ||
        inverter.pwm_mode == PwmMode::Overmodulation) {
        const double mode_gain = inverter.pwm_mode == PwmMode::Overmodulation ? 0.65 : 1.0;
        for (int carrier_order : config_.pwm_carrier_orders) {
            const double carrier = inverter.carrier_frequency_hz * static_cast<double>(carrier_order);
            const double decay = std::pow(config_.pwm_harmonic_decay, static_cast<double>(carrier_order - 1));
            add(carrier, base_force_n * config_.pwm_force_ratio * decay * mode_gain,
                AcousticSourceKind::Electromagnetic, "pwm-carrier-" + std::to_string(carrier_order));
            for (int sideband : config_.electromagnetic_force_orders) {
                const double offset = static_cast<double>(sideband) * fe;
                add(carrier - offset, base_force_n * config_.pwm_force_ratio * decay * mode_gain /
                    static_cast<double>(sideband + 1), AcousticSourceKind::Electromagnetic, "pwm-lower-sideband");
                add(carrier + offset, base_force_n * config_.pwm_force_ratio * decay * mode_gain /
                    static_cast<double>(sideband + 1), AcousticSourceKind::Electromagnetic, "pwm-upper-sideband");
            }
        }
    }
    if (inverter.pwm_mode == PwmMode::OnePulse) {
        add(5.0 * fe, base_force_n * config_.pwm_force_ratio * 0.20,
            AcousticSourceKind::Electromagnetic, "one-pulse-5th");
        add(7.0 * fe, base_force_n * config_.pwm_force_ratio * 0.12,
            AcousticSourceKind::Electromagnetic, "one-pulse-7th");
    }
    add(shaft_hz * static_cast<double>(config_.gear_mesh_teeth),
        base_force_n * config_.gear_mesh_force_ratio, AcousticSourceKind::GearMesh, "gear-mesh");
    add(shaft_hz * config_.bearing_order, base_force_n * config_.bearing_force_ratio,
        AcousticSourceKind::Bearing, "bearing-characteristic");
    add(shaft_hz * config_.fan_speed_ratio * static_cast<double>(config_.fan_blade_count),
        base_force_n * config_.fan_force_ratio, AcousticSourceKind::CoolingFan, "cooling-fan-blade-pass");

    std::vector<CabinSpectralLine> result;
    result.reserve(sources.size());
    for (const auto& source : sources) {
        const auto mt = interpolate_transfer(source.frequency, config_.motor_transfer);
        const auto bt = interpolate_transfer(source.frequency, config_.bogie_transfer);
        const auto bodyt = interpolate_transfer(source.frequency, config_.body_transfer);
        const auto ct = interpolate_transfer(source.frequency, config_.cabin_transfer);
        const double motor_disp = source.force * config_.motor_static_m_per_n *
            modal_gain(source.frequency, config_.motor_modes) * mt.first;
        const double bogie_disp = motor_disp * config_.bogie_static_gain *
            modal_gain(source.frequency, config_.bogie_modes) * bt.first;
        const double body_disp = bogie_disp * config_.body_static_gain *
            modal_gain(source.frequency, config_.body_modes) * bodyt.first;
        const double cabin = body_disp * config_.cabin_static_pa_per_m *
            modal_gain(source.frequency, config_.cabin_modes) * ct.first;
        const double omega = 2.0 * std::numbers::pi * source.frequency;
        const double transfer_phase = mt.second + bt.second + bodyt.second + ct.second;
        const double left_y = config_.listener_y_m - config_.ear_spacing_m/2.0;
        const double right_y = config_.listener_y_m + config_.ear_spacing_m/2.0;
        const double left_distance = distance3(config_.source_x_m, config_.source_y_m, config_.source_z_m,
                                               config_.listener_x_m, left_y, config_.listener_z_m);
        const double right_distance = distance3(config_.source_x_m, config_.source_y_m, config_.source_z_m,
                                                config_.listener_x_m, right_y, config_.listener_z_m);
        const auto left_room = room_response(config_, source.frequency, left_y, left_distance);
        const auto right_room = room_response(config_, source.frequency, right_y, right_distance);
        const double left_amp = cabin * config_.left_gain * left_room.first;
        const double right_amp = cabin * config_.right_gain * right_room.first;
        result.push_back({source.frequency, source.kind, source.label, source.force,
            motor_disp, bogie_disp, body_disp, cabin, left_amp, right_amp,
            transfer_phase - omega * config_.left_delay_seconds + left_room.second,
            transfer_phase - omega * config_.right_delay_seconds + right_room.second,
            spl_db(left_amp), spl_db(right_amp), left_room.first, right_room.first});
    }
    return result;
}
} // namespace ptm
