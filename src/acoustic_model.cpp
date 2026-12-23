#include "ptm/acoustic_model.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace ptm {
namespace {
constexpr double mu0 = 4.0 * std::numbers::pi * 1.0e-7;

void validate_modes(const std::vector<StructuralMode>& modes, const char* stage) {
    for (const auto& mode : modes) {
        if (!std::isfinite(mode.natural_frequency_hz) || mode.natural_frequency_hz <= 0.0 ||
            !std::isfinite(mode.damping_ratio) || mode.damping_ratio <= 0.0 ||
            mode.damping_ratio > 1.0 || !std::isfinite(mode.modal_gain) || mode.modal_gain < 0.0) {
            throw std::invalid_argument(std::string("invalid ") + stage + " structural mode");
        }
    }
}

double modal_gain(double frequency, const std::vector<StructuralMode>& modes) {
    double response = 1.0;
    for (const auto& mode : modes) {
        const double ratio = frequency / mode.natural_frequency_hz;
        const double real = 1.0 - ratio * ratio;
        const double imaginary = 2.0 * mode.damping_ratio * ratio;
        response += mode.modal_gain / std::hypot(real, imaginary);
    }
    return response;
}

bool finite_electrical(const ElectricalState& state) {
    return std::isfinite(state.electrical_frequency_hz) &&
           std::isfinite(state.stator_flux_wb) &&
           std::isfinite(state.estimated_torque_nm);
}
}

AcousticModel::AcousticModel(AcousticConfig config) : config_(std::move(config)) {
    const double scalars[] = {config_.effective_airgap_area_m2, config_.pwm_force_ratio,
        config_.motor_static_m_per_n, config_.bogie_static_gain, config_.body_static_gain,
        config_.cabin_static_pa_per_m, config_.left_gain, config_.right_gain,
        config_.left_delay_seconds, config_.right_delay_seconds};
    for (double value : scalars)
        if (!std::isfinite(value)) throw std::invalid_argument("acoustic configuration values must be finite");
    if (config_.effective_airgap_area_m2 <= 0.0 || config_.pwm_force_ratio < 0.0 ||
        config_.motor_static_m_per_n < 0.0 || config_.bogie_static_gain < 0.0 ||
        config_.body_static_gain < 0.0 || config_.cabin_static_pa_per_m < 0.0 ||
        config_.left_gain < 0.0 || config_.right_gain < 0.0 ||
        config_.left_delay_seconds < 0.0 || config_.right_delay_seconds < 0.0)
        throw std::invalid_argument("acoustic gains/area must be nonnegative and delays must be >= 0");
    validate_modes(config_.motor_modes, "motor");
    validate_modes(config_.bogie_modes, "bogie");
    validate_modes(config_.body_modes, "body");
    validate_modes(config_.cabin_modes, "cabin");
}

std::vector<CabinSpectralLine> AcousticModel::evaluate(
    const ElectricalState& electrical, const MotorConfig& motor, const InverterConfig& inverter) const {
    if (!finite_electrical(electrical) || electrical.electrical_frequency_hz < 0.0 ||
        electrical.stator_flux_wb < 0.0 || !std::isfinite(motor.pole_pairs) ||
        motor.pole_pairs <= 0 || !std::isfinite(inverter.carrier_frequency_hz) ||
        inverter.carrier_frequency_hz <= 0.0)
        throw std::invalid_argument("invalid electrical state or motor/inverter configuration");

    const double flux_density_t = electrical.stator_flux_wb /
        std::max(std::sqrt(2.0) * config_.effective_airgap_area_m2, 1.0e-12);
    const double maxwell_pressure_pa = flux_density_t * flux_density_t / (2.0 * mu0);
    const double base_force_n = maxwell_pressure_pa * config_.effective_airgap_area_m2;
    if (!std::isfinite(base_force_n)) throw std::overflow_error("Maxwell-stress force overflow");

    const double twice_electrical = 2.0 * electrical.electrical_frequency_hz;
    std::vector<std::pair<double, double>> sources;
    if (twice_electrical > 0.0) sources.emplace_back(twice_electrical, base_force_n);
    if (config_.pwm_force_ratio > 0.0) {
        if (twice_electrical > 1.0e-9) {
            const double lower = inverter.carrier_frequency_hz - twice_electrical;
            if (lower > 0.0) sources.emplace_back(lower, base_force_n * config_.pwm_force_ratio);
            sources.emplace_back(inverter.carrier_frequency_hz + twice_electrical,
                                 base_force_n * config_.pwm_force_ratio);
        } else {
            sources.emplace_back(inverter.carrier_frequency_hz,
                                 base_force_n * config_.pwm_force_ratio);
        }
    }

    std::vector<CabinSpectralLine> result;
    result.reserve(sources.size());
    for (const auto& [frequency, force] : sources) {
        const double motor = force * config_.motor_static_m_per_n *
                             modal_gain(frequency, config_.motor_modes);
        const double bogie = motor * config_.bogie_static_gain *
                             modal_gain(frequency, config_.bogie_modes);
        const double body = bogie * config_.body_static_gain *
                            modal_gain(frequency, config_.body_modes);
        const double cabin = body * config_.cabin_static_pa_per_m *
                             modal_gain(frequency, config_.cabin_modes);
        const double omega = 2.0 * std::numbers::pi * frequency;
        result.push_back({frequency, force, motor, bogie, body, cabin,
            cabin * config_.left_gain, cabin * config_.right_gain,
            -omega * config_.left_delay_seconds, -omega * config_.right_delay_seconds});
    }
    return result;
}

} // namespace ptm
