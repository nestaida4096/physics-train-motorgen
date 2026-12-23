#include "ptm/acoustic_model.hpp"
#include "ptm/electrical_model.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

static void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}

int main() {
    try {
        ptm::VehicleProfile profile;
        const ptm::ElectricalModel electrical_model(profile);
        const auto electrical = electrical_model.evaluate(
            {20.0, 0.0, 0.5, ptm::OperatingMode::Motoring}, 0.001);
        const ptm::AcousticModel acoustic;
        const auto lines = acoustic.evaluate(electrical, profile.motor, profile.inverter);
        require(lines.size() == 3, "expected electromagnetic and two PWM sideband lines");
        require(std::abs(lines.front().frequency_hz - 2.0 * electrical.electrical_frequency_hz) < 1e-10,
                "Maxwell stress dominant component is twice electrical frequency");
        for (const auto& line : lines) {
            require(std::isfinite(line.electromagnetic_force_n) && line.electromagnetic_force_n >= 0.0,
                    "finite Maxwell force");
            require(std::isfinite(line.cabin_pressure_pa) && line.cabin_pressure_pa >= 0.0,
                    "finite cabin pressure");
            require(line.left_pressure_amplitude_pa >= line.right_pressure_amplitude_pa,
                    "left/right gain relationship");
            require(line.right_phase_rad < line.left_phase_rad,
                    "right listener delay creates additional phase lag");
        }

        auto doubled_flux = electrical;
        doubled_flux.stator_flux_wb *= 2.0;
        const auto doubled = acoustic.evaluate(doubled_flux, profile.motor, profile.inverter);
        require(std::abs(doubled.front().electromagnetic_force_n /
                         lines.front().electromagnetic_force_n - 4.0) < 1e-10,
                "Maxwell stress scales with flux squared");

        auto low_damping_config = ptm::AcousticConfig{};
        low_damping_config.motor_modes = {{lines.front().frequency_hz, 0.02, 1.0}};
        low_damping_config.bogie_modes.clear();
        low_damping_config.body_modes.clear();
        low_damping_config.cabin_modes.clear();
        auto high_damping_config = low_damping_config;
        high_damping_config.motor_modes[0].damping_ratio = 0.2;
        const auto low_damping = ptm::AcousticModel(low_damping_config).evaluate(
            electrical, profile.motor, profile.inverter);
        const auto high_damping = ptm::AcousticModel(high_damping_config).evaluate(
            electrical, profile.motor, profile.inverter);
        require(low_damping.front().cabin_pressure_pa > high_damping.front().cabin_pressure_pa,
                "higher damping reduces resonant response");

        auto shifted = low_damping_config;
        shifted.motor_modes[0].natural_frequency_hz *= 1.5;
        const auto shifted_response = ptm::AcousticModel(shifted).evaluate(
            electrical, profile.motor, profile.inverter);
        require(low_damping.front().cabin_pressure_pa > shifted_response.front().cabin_pressure_pa,
                "modal resonance increases response at natural frequency");

        const auto repeat = acoustic.evaluate(electrical, profile.motor, profile.inverter);
        require(repeat.size() == lines.size(), "deterministic line count");
        for (std::size_t i = 0; i < lines.size(); ++i)
            require(repeat[i].cabin_pressure_pa == lines[i].cabin_pressure_pa,
                    "deterministic acoustic result");

        bool invalid = false;
        try {
            auto config = ptm::AcousticConfig{};
            config.motor_modes[0].damping_ratio = 0.0;
            (void)ptm::AcousticModel(config);
        } catch (const std::invalid_argument&) { invalid = true; }
        require(invalid, "reject invalid damping ratio");

        auto stopped = electrical;
        stopped.electrical_frequency_hz = 0.0;
        require(acoustic.evaluate(stopped, profile.motor, profile.inverter).size() == 1,
                "stationary electrical state retains PWM carrier force component");
        std::cout << "Phase 2 electromagnetic/acoustic tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "PHASE 2 TEST FAILURE: " << error.what() << '\n';
        return 1;
    }
}
