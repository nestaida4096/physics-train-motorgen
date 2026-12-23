#include "ptm/profile.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <stdexcept>

namespace ptm {
using json = nlohmann::json;

void validate_profile(const VehicleProfile& p) {
    if (p.name.empty()) throw std::invalid_argument("profile.name must not be empty");
    if (!(p.wheel_diameter_m > 0.0)) throw std::invalid_argument("wheel_diameter_m must be positive");
    if (!(p.gear_ratio > 0.0)) throw std::invalid_argument("gear_ratio must be positive");
    if (p.inverter.levels != 2 && p.inverter.levels != 3) throw std::invalid_argument("inverter.levels must be 2 or 3");
    if (!(p.inverter.dc_link_voltage_v > 0.0)) throw std::invalid_argument("dc_link_voltage_v must be positive");
    if (!(p.inverter.carrier_frequency_hz > 0.0)) throw std::invalid_argument("carrier_frequency_hz must be positive");
    if (p.inverter.pole_pairs <= 0 || p.motor.pole_pairs <= 0) throw std::invalid_argument("pole_pairs must be positive");
    if (!(p.motor.rated_power_w > 0.0) || !(p.motor.rated_voltage_v > 0.0))
        throw std::invalid_argument("motor ratings must be positive");
    if (!(p.motor.stator_resistance_ohm > 0.0) || !(p.motor.inductance_h > 0.0) || !(p.motor.rated_flux_wb > 0.0))
        throw std::invalid_argument("motor electrical parameters must be positive");
}

VehicleProfile load_profile(const std::filesystem::path& path) {
    std::ifstream stream(path);
    if (!stream) throw std::runtime_error("cannot open profile: " + path.string());
    const auto j = json::parse(stream);
    VehicleProfile p;
    p.name = j.at("name").get<std::string>();
    p.wheel_diameter_m = j.at("vehicle").at("wheel_diameter_m").get<double>();
    p.gear_ratio = j.at("vehicle").at("gear_ratio").get<double>();
    const auto& inv = j.at("inverter");
    p.inverter.levels = inv.at("levels").get<int>();
    p.inverter.dc_link_voltage_v = inv.at("dc_link_voltage_v").get<double>();
    p.inverter.carrier_frequency_hz = inv.at("carrier_frequency_hz").get<double>();
    const auto pwm = inv.at("pwm_mode").get<std::string>();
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
    p.motor.pole_pairs = motor.at("pole_pairs").get<int>();
    p.motor.rated_power_w = motor.at("rated_power_w").get<double>();
    p.motor.rated_voltage_v = motor.at("rated_voltage_v").get<double>();
    p.motor.stator_resistance_ohm = motor.at("stator_resistance_ohm").get<double>();
    p.motor.inductance_h = motor.at("inductance_h").get<double>();
    p.motor.rated_flux_wb = motor.at("rated_flux_wb").get<double>();
    validate_profile(p);
    return p;
}
}
