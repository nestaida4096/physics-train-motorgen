#pragma once
#include "ptm/types.hpp"
#include "ptm/master_controller.hpp"
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>

namespace ptm {
struct LiveControlState {
    std::string master_position{"P3"};
    bool brake_interlock_active{false};
    bool emergency_brake_latched{false};
    PwmMode pwm_mode{PwmMode::Asynchronous};
    double carrier_frequency_hz{900.0};
    int pulse_ratio{15};
};
inline MasterControllerCommand live_master_command(const LiveControlState& state) {
    return master_controller_command(state.master_position);
}
inline void validate_live_control(const LiveControlState& s) {
    (void)live_master_command(s);
    if (!std::isfinite(s.carrier_frequency_hz) ||
        s.carrier_frequency_hz < 300.0 || s.carrier_frequency_hz > 12000.0 ||
        s.pulse_ratio < 3 || s.pulse_ratio > 31 || (s.pulse_ratio % 2) == 0)
        throw std::invalid_argument("live control requires carrier [300,12000] Hz and odd pulse ratio [3,31]");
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
        if (key == "master") {
            const auto next_command = master_controller_command(value);
            if (current.emergency_brake_latched &&
                next_command.action != MasterControllerAction::Neutral)
                throw std::invalid_argument("emergency brake is latched; move the master controller to N before any other position");
            if (current.brake_interlock_active &&
                next_command.action == MasterControllerAction::Power)
                throw std::invalid_argument("brake-to-power transition requires an intermediate N position");
            current.master_position = value;
            if (next_command.action == MasterControllerAction::EmergencyBrake) {
                current.brake_interlock_active = true;
                current.emergency_brake_latched = true;
            } else if (next_command.action == MasterControllerAction::ServiceBrake) {
                current.brake_interlock_active = true;
            } else if (next_command.action == MasterControllerAction::Neutral) {
                current.brake_interlock_active = false;
                current.emergency_brake_latched = false;
            }
            continue;
        }
        if (key == "pwm_mode") {
            if (value == "sinusoidal") current.pwm_mode = PwmMode::Sinusoidal;
            else if (value == "asynchronous") current.pwm_mode = PwmMode::Asynchronous;
            else if (value == "synchronous") current.pwm_mode = PwmMode::Synchronous;
            else if (value == "overmodulation") current.pwm_mode = PwmMode::Overmodulation;
            else if (value == "onepulse") current.pwm_mode = PwmMode::OnePulse;
            else throw std::invalid_argument("invalid PWM mode");
            continue;
        }
        if (key == "carrier") current.carrier_frequency_hz = std::stod(value, &used);
        else if (key == "pulse_ratio") current.pulse_ratio = std::stoi(value, &used);
        else throw std::invalid_argument("unknown live control key: " + key +
            "; vehicle speed and acceleration are outputs of the vehicle dynamics model");
        if (used != value.size()) throw std::invalid_argument("invalid numeric live control value");
    }
    validate_live_control(current);
    return current;
}
} // namespace ptm
