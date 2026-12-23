#pragma once
#include "ptm/types.hpp"
#include "ptm/master_controller.hpp""
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>

namespace ptm {
struct LiveControlState {
    double vehicle_speed_mps{20.0};
    double acceleration_mps2{0.0};
    double notch{0.7};
    OperatingMode mode{OperatingMode::Motoring};
    std::string master_position{"P3"};
    PwmMode pwm_mode{PwmMode::Asynchronous};
    double carrier_frequency_hz{900.0};
    int pulse_ratio{15};
};
inline void validate_live_control(const LiveControlState& s) {
    if (!std::isfinite(s.vehicle_speed_mps) || s.vehicle_speed_mps < 0.0 || s.vehicle_speed_mps > 150.0 ||
        !std::isfinite(s.acceleration_mps2) || s.acceleration_mps2 < -3.0 || s.acceleration_mps2 > 3.0 ||
        !std::isfinite(s.notch) || s.notch < 0.0 || s.notch > 1.0 ||
        !std::isfinite(s.carrier_frequency_hz) || s.carrier_frequency_hz < 300.0 || s.carrier_frequency_hz > 12000.0 ||
        s.pulse_ratio < 3 || s.pulse_ratio > 31 || (s.pulse_ratio % 2) == 0)
        throw std::invalid_argument("live control requires speed [0,150] m/s, acceleration [-3,3] m/s^2, notch [0,1], carrier [300,12000] Hz and odd pulse ratio [3,31]");
}
inline LiveControlState parse_live_control(const std::string& command, LiveControlState current) {
    std::istringstream input(command);
    std::string token;
    while (input >> token) {
        const auto equal = token.find('=');
        if (equal == std::string::npos || equal == 0U || equal + 1U == token.size())
            throw std::invalid_argument("control tokens must use key=value syntax");
        const auto key = token.substr(0, equal);
        const auto value = token.substr(equal + 1U);
        std::size_t used = 0;
        if (key == "speed") current.vehicle_speed_mps = std::stod(value, &used);
        else if (key == "accel") current.acceleration_mps2 = std::stod(value, &used);
        else if (key == "notch") current.notch = std::stod(value, &used);
        else if (key == "master") {
            const auto command = master_controller_command(value);
            current.master_position = value;
            current.notch = command.demand;
            if (command.action == MasterControllerAction::Power) current.mode = OperatingMode::Motoring;
            else if (command.action == MasterControllerAction::Neutral) current.mode = OperatingMode::Coast;
            else current.mode = OperatingMode::ElectricBraking;
            continue;
        }
        else if (key == "mode") {
            if (value == "motoring") current.mode = OperatingMode::Motoring;
            else if (value == "coast") current.mode = OperatingMode::Coast;
            else if (value == "brake") current.mode = OperatingMode::ElectricBraking;
            else throw std::invalid_argument("mode must be motoring, coast or brake");
            continue;
        } else if (key == "pwm_mode") {
            if (value == "sinusoidal") current.pwm_mode = PwmMode::Sinusoidal;
            else if (value == "asynchronous") current.pwm_mode = PwmMode::Asynchronous;
            else if (value == "synchronous") current.pwm_mode = PwmMode::Synchronous;
            else if (value == "overmodulation") current.pwm_mode = PwmMode::Overmodulation;
            else if (value == "onepulse") current.pwm_mode = PwmMode::OnePulse;
            else throw std::invalid_argument("invalid PWM mode");
            continue;
        } else if (key == "carrier") current.carrier_frequency_hz = std::stod(value, &used);
        else if (key == "pulse_ratio") current.pulse_ratio = std::stoi(value, &used);
        else throw std::invalid_argument("unknown live control key: " + key);
        if (used != value.size()) throw std::invalid_argument("invalid numeric live control value");
    }
    validate_live_control(current);
    return current;
}
} // namespace ptm
