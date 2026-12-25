#pragma once

#include <array>
#include <stdexcept>
#include <string>
#include <string_view>

namespace ptm {

enum class MasterControllerPosition {
    EmergencyBrake,
    Brake8, Brake7, Brake6, Brake5, Brake4, Brake3, Brake2, Brake1,
    Neutral,
    Power1, Power2, Power3, Power4, Power5
};

enum class MasterControllerAction { EmergencyBrake, ServiceBrake, Neutral, Power };

struct MasterControllerCommand {
    MasterControllerPosition position{MasterControllerPosition::Neutral};
    MasterControllerAction action{MasterControllerAction::Neutral};
    double demand{}; // [0,1], magnitude only; sign is represented by action.
};

inline constexpr std::array<std::string_view, 15> master_controller_labels{
    "EB", "B8", "B7", "B6", "B5", "B4", "B3", "B2", "B1",
    "N", "P1", "P2", "P3", "P4", "P5"
};

inline MasterControllerCommand master_controller_command(std::string_view label) {
    for (std::size_t i = 0; i < master_controller_labels.size(); ++i) {
        if (master_controller_labels[i] != label) continue;
        if (i == 0) return {MasterControllerPosition::EmergencyBrake, MasterControllerAction::EmergencyBrake, 1.0};
        if (i <= 8) {
            const auto level = static_cast<double>(9 - i);
            return {static_cast<MasterControllerPosition>(i), MasterControllerAction::ServiceBrake, level / 8.0};
        }
        if (i == 9) return {MasterControllerPosition::Neutral, MasterControllerAction::Neutral, 0.0};
        const auto level = static_cast<double>(i - 9);
        return {static_cast<MasterControllerPosition>(i), MasterControllerAction::Power, level / 5.0};
    }
    throw std::invalid_argument("master controller position must be EB, B8-B1, N or P1-P5");
}

} // namespace ptm
