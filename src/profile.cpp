#include "ptm/profile.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace ptm {
using json = nlohmann::json;

void validate_profile(const VehicleProfile& p) {
    if (p.name.empty()) throw std::invalid_argument("profile.name must not be empty");
    const auto positive_finite = [](double value) { return value > 0.0 && std::isfinite(value); };
    if (!positive_finite(p.wheel_diameter_m)) throw std::invalid_argument("wheel_diameter_m must be finite and positive");
    if (!positive_finite(p.gear_ratio)) throw std::invalid_argument("gear_ratio must be finite and positive");
    if (!positive_finite(p.mass_kg) || !positive_finite(p.rotating_mass_factor) ||
        p.rotating_mass_factor < 1.0 || p.rotating_mass_factor > 1.3 ||
        p.motor_count <= 0 || p.motor_count > 32 ||
        !positive_finite(p.drive_efficiency) || p.drive_efficiency > 1.0 ||
        !positive_finite(p.max_tractive_force_n) ||
        !positive_finite(p.max_service_brake_force_n) ||
        !positive_finite(p.max_emergency_brake_force_n) ||
        p.max_emergency_brake_force_n < p.max_service_brake_force_n ||
        !std::isfinite(p.davis_a_n) || p.davis_a_n < 0.0 ||
        !std::isfinite(p.davis_b_n_per_mps) || p.davis_b_n_per_mps < 0.0 ||
        !std::isfinite(p.davis_c_n_per_mps2) || p.davis_c_n_per_mps2 < 0.0)
        throw std::invalid_argument("vehicle dynamics parameters are outside valid ranges");
    if (p.inverter.levels != 2 && p.inverter.levels != 3) throw std::invalid_argument("inverter.levels must be 2 or 3");
    if (!positive_finite(p.inverter.dc_link_voltage_v) || !positive_finite(p.inverter.carrier_frequency_hz))
        throw std::invalid_argument("inverter voltage/frequency must be finite and positive");
    if (p.motor.pole_pairs <= 0 || !positive_finite(p.motor.rated_power_w) ||
        !positive_finite(p.motor.rated_voltage_v) || !positive_finite(p.motor.rated_frequency_hz) || !positive_finite(p.motor.rated_current_a))
        throw std::invalid_argument("motor ratings and pole pairs must be finite and positive");
    const double parameters[] = {
        p.motor.stator_resistance_ohm, p.motor.rotor_resistance_ohm,
        p.motor.stator_leakage_inductance_h, p.motor.rotor_leakage_inductance_h,
        p.motor.magnetizing_inductance_h, p.motor.d_axis_inductance_h,
        p.motor.q_axis_inductance_h, p.motor.magnet_flux_wb
    };
    for (double value : parameters)
        if (!positive_finite(value)) throw std::invalid_argument("motor electrical parameters must be finite and positive");
    if (!(p.motor.rated_slip > 0.0 && p.motor.rated_slip < 1.0) || !std::isfinite(p.motor.rated_slip))
        throw std::invalid_argument("motor.rated_slip must be finite and between 0 and 1");
}

VehicleProfile load_profile(const std::filesystem::path& path) {
    std::ifstream stream(path);
    if (!stream) throw std::runtime_error("cannot open profile: " + path.string());
    const auto j = json::parse(stream);
    VehicleProfile p;
    p.name = j.at("name").get<std::string>();
    p.wheel_diameter_m = j.at("vehicle").at("wheel_diameter_m").get<double>();
    p.gear_ratio = j.at("vehicle").at("gear_ratio").get<double>();
    const auto& vehicle = j.at("vehicle");
    p.mass_kg = vehicle.value("mass_kg", p.mass_kg);
    p.rotating_mass_factor = vehicle.value("rotating_mass_factor", p.rotating_mass_factor);
    p.motor_count = vehicle.value("motor_count", p.motor_count);
    p.drive_efficiency = vehicle.value("drive_efficiency", p.drive_efficiency);
    p.max_tractive_force_n = vehicle.value("max_tractive_force_n", p.max_tractive_force_n);
    p.max_service_brake_force_n = vehicle.value("max_service_brake_force_n", p.max_service_brake_force_n);
    p.max_emergency_brake_force_n = vehicle.value("max_emergency_brake_force_n", p.max_emergency_brake_force_n);
    p.davis_a_n = vehicle.value("davis_a_n", p.davis_a_n);
    p.davis_b_n_per_mps = vehicle.value("davis_b_n_per_mps", p.davis_b_n_per_mps);
    p.davis_c_n_per_mps2 = vehicle.value("davis_c_n_per_mps2", p.davis_c_n_per_mps2);
    const auto& inverter = j.at("inverter");
    if (!inverter.at("levels").is_number_integer())
        throw std::invalid_argument("inverter.levels must be an integer");
    p.inverter.levels = inverter.at("levels").get<int>();
    p.inverter.dc_link_voltage_v = inverter.at("dc_link_voltage_v").get<double>();
    p.inverter.carrier_frequency_hz = inverter.at("carrier_frequency_hz").get<double>();
    const auto pwm = inverter.at("pwm_mode").get<std::string>();
    if (pwm == "sinusoidal") p.inverter.pwm_mode = PwmMode::Sinusoidal;
    else if (pwm == "asynchronous") p.inverter.pwm_mode = PwmMode::Asynchronous;
    else if (pwm == "synchronous") p.inverter.pwm_mode = PwmMode::Synchronous;
    else if (pwm == "overmodulation") p.inverter.pwm_mode = PwmMode::Overmodulation;
    else if (pwm == "one_pulse") p.inverter.pwm_mode = PwmMode::OnePulse;
    else throw std::invalid_argument("unsupported inverter.pwm_mode: " + pwm);
    const auto& motor = j.at("motor");
    const auto type = motor.at("type").get<std::string>();
    if (type == "induction") p.motor.type = MotorType::Induction;
    else if (type == "pmsm") p.motor.type = MotorType::Pmsm;
    else throw std::invalid_argument("unsupported motor.type: " + type);
    if (!motor.at("pole_pairs").is_number_integer())
        throw std::invalid_argument("motor.pole_pairs must be an integer");
    p.motor.pole_pairs = motor.at("pole_pairs").get<int>();
    p.motor.rated_power_w = motor.at("rated_power_w").get<double>();
    p.motor.rated_voltage_v = motor.at("rated_voltage_v").get<double>();
    p.motor.rated_frequency_hz = motor.value("rated_frequency_hz", p.motor.rated_frequency_hz);
    p.motor.stator_resistance_ohm = motor.at("stator_resistance_ohm").get<double>();
    p.motor.rotor_resistance_ohm = motor.value("rotor_resistance_ohm", p.motor.rotor_resistance_ohm);
    p.motor.stator_leakage_inductance_h = motor.value("stator_leakage_inductance_h", p.motor.stator_leakage_inductance_h);
    p.motor.rotor_leakage_inductance_h = motor.value("rotor_leakage_inductance_h", p.motor.rotor_leakage_inductance_h);
    p.motor.magnetizing_inductance_h = motor.value("magnetizing_inductance_h", p.motor.magnetizing_inductance_h);
    p.motor.d_axis_inductance_h = motor.value("d_axis_inductance_h", p.motor.d_axis_inductance_h);
    p.motor.q_axis_inductance_h = motor.value("q_axis_inductance_h", p.motor.q_axis_inductance_h);
    p.motor.magnet_flux_wb = motor.value("magnet_flux_wb", p.motor.magnet_flux_wb);
    p.motor.rated_slip = motor.value("rated_slip", p.motor.rated_slip);
    p.motor.rated_current_a = motor.value("rated_current_a", p.motor.rated_current_a);
    validate_profile(p);
    return p;
}
}
