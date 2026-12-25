#include "ptm/acoustic_model.hpp"
#include "ptm/acoustic_analysis.hpp"
#include "ptm/electrical_model.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <filesystem>
#include <fstream>
#include <string>
#include <iterator>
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
        require(lines.size() > 10, "expanded electromagnetic and auxiliary source set");
        const auto find = [&](ptm::AcousticSourceKind kind) {
            return std::find_if(lines.begin(), lines.end(), [&](const auto& line) { return line.source_kind == kind; });
        };
        require(find(ptm::AcousticSourceKind::GearMesh) != lines.end(), "gear mesh source");
        require(find(ptm::AcousticSourceKind::Bearing) != lines.end(), "bearing source");
        require(find(ptm::AcousticSourceKind::CoolingFan) != lines.end(), "cooling fan source");
        for (const auto& line : lines) {
            require(std::isfinite(line.frequency_hz) && line.frequency_hz > 0.0, "finite positive frequency");
            require(std::isfinite(line.cabin_pressure_pa) && line.cabin_pressure_pa >= 0.0, "finite cabin pressure");
        }

        auto doubled_flux = electrical;
        doubled_flux.stator_flux_wb *= 2.0;
        const auto doubled = acoustic.evaluate(doubled_flux, profile.motor, profile.inverter);
        require(std::abs(doubled.front().electromagnetic_force_n /
                         lines.front().electromagnetic_force_n - 4.0) < 1e-10,
                "Maxwell stress scales with flux squared");

        auto resonant = ptm::AcousticConfig{};
        resonant.electromagnetic_force_orders = {2};
        resonant.pwm_carrier_orders.clear();
        resonant.slot_pass_ratio = 0.0;
        resonant.gear_mesh_force_ratio = 0.0;
        resonant.bearing_force_ratio = 0.0;
        resonant.fan_force_ratio = 0.0;
        const double target = 2.0 * electrical.electrical_frequency_hz;
        resonant.motor_modes = {{target, 0.02, 1.0}};
        resonant.bogie_modes.clear(); resonant.body_modes.clear(); resonant.cabin_modes.clear();
        auto damped = resonant;
        damped.motor_modes[0].damping_ratio = 0.2;
        const auto low = ptm::AcousticModel(resonant).evaluate(electrical, profile.motor, profile.inverter);
        const auto high = ptm::AcousticModel(damped).evaluate(electrical, profile.motor, profile.inverter);
        require(low.front().cabin_pressure_pa > high.front().cabin_pressure_pa, "damping lowers resonance");

        auto measured = resonant;
        measured.motor_transfer = {{10.0, 1.0, 0.0}, {1000.0, 0.5, 0.2}};
        measured.transfer_data_is_measured = true;
        measured.transfer_data_provenance = "synthetic unit-test calibration fixture";
        const auto with_transfer = ptm::AcousticModel(measured).evaluate(electrical, profile.motor, profile.inverter);
        require(with_transfer.front().motor_displacement_m < low.front().motor_displacement_m,
                "transfer magnitude curve applied");
        require(with_transfer.front().left_phase_rad > low.front().left_phase_rad,
                "transfer phase curve applied");

        bool rejected = false;
        try {
            auto invalid = resonant;
            invalid.transfer_data_is_measured = true;
            (void)ptm::AcousticModel(invalid);
        } catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "measured transfer data requires provenance");

        auto invalid_curve = resonant;
        invalid_curve.motor_transfer = {{100.0, 1.0, 0.0}, {50.0, 0.5, 0.0}};
        rejected = false;
        try { (void)ptm::AcousticModel(invalid_curve); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "transfer frequencies must be strictly increasing");

        const auto has_label = [](const auto& spectrum, const std::string& label) {
            return std::any_of(spectrum.begin(), spectrum.end(),
                [&](const auto& line) { return line.source_label == label; });
        };
        require(has_label(lines, "pwm-carrier-1"), "asynchronous PWM exposes carrier spectral line");
        auto sinusoidal_inverter = profile.inverter;
        sinusoidal_inverter.pwm_mode = ptm::PwmMode::Sinusoidal;
        const auto sinusoidal_lines = acoustic.evaluate(electrical, profile.motor, sinusoidal_inverter);
        require(!has_label(sinusoidal_lines, "pwm-carrier-1"),
                "sinusoidal averaged mode suppresses switching carrier lines");
        auto one_pulse_inverter = profile.inverter;
        one_pulse_inverter.pwm_mode = ptm::PwmMode::OnePulse;
        const auto one_pulse_lines = acoustic.evaluate(electrical, profile.motor, one_pulse_inverter);
        require(has_label(one_pulse_lines, "one-pulse-5th") &&
                !has_label(one_pulse_lines, "pwm-carrier-1"),
                "one-pulse mode emits low-order harmonics without carrier family");

        const auto repeat = acoustic.evaluate(electrical, profile.motor, profile.inverter);
        require(repeat.size() == lines.size(), "deterministic source count");
        for (std::size_t i = 0; i < lines.size(); ++i)
            require(repeat[i].cabin_pressure_pa == lines[i].cabin_pressure_pa, "deterministic output");

        auto no_reflections = ptm::AcousticConfig{};
        no_reflections.include_first_order_reflections = false;
        const auto direct = ptm::AcousticModel(no_reflections).evaluate(
            electrical, profile.motor, profile.inverter);
        const auto reflected = acoustic.evaluate(electrical, profile.motor, profile.inverter);
        require(direct.size() == reflected.size(), "reflection path preserves spectral line count");
        require(std::abs(direct.front().reflection_gain_left - 1.0) < 1e-12,
                "direct-only room response has unit reflection gain");
        require(std::isfinite(reflected.front().left_spl_db) &&
                std::isfinite(reflected.front().right_spl_db), "finite listener SPL diagnostics");
        require(std::abs(reflected.front().reflection_gain_left - 1.0) > 1e-8,
                "first-order reflections alter room response");
        auto invalid_geometry = ptm::AcousticConfig{};
        invalid_geometry.listener_x_m = invalid_geometry.cabin_length_m + 1.0;
        rejected = false;
        try { (void)ptm::AcousticModel(invalid_geometry); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "listener outside cabin is rejected");

        const auto spectrum_path = std::filesystem::temp_directory_path() / "ptm-phase2-spectrum-test.csv";
        const auto sweep_path = std::filesystem::temp_directory_path() / "ptm-phase2-sweep-test.csv";
        const auto svg_path = std::filesystem::temp_directory_path() / "ptm-phase2-spectrum-test.svg";
        ptm::write_acoustic_spectrum_csv(spectrum_path, reflected);
        ptm::write_acoustic_spectrum_svg(svg_path, reflected);
        const auto sweep_rows = ptm::write_acoustic_parameter_sweep_csv(
            sweep_path, profile, {10.0, 20.0}, {0.5, 1.0});
        require(sweep_rows > 0, "parameter sweep emits rows");
        std::ifstream spectrum_file(spectrum_path);
        std::ifstream sweep_file(sweep_path);
        std::ifstream svg_file(svg_path);
        std::string spectrum_header, sweep_header;
        std::getline(spectrum_file, spectrum_header);
        std::getline(sweep_file, sweep_header);
        require(spectrum_header.find("left_spl_db") != std::string::npos,
                "spectrum CSV exposes SPL diagnostics");
        std::string svg_header;
        std::getline(svg_file, svg_header);
        require(svg_header.find("<svg") != std::string::npos, "SVG spectrum visualization is generated");
        require(sweep_header.find("speed_mps") != std::string::npos &&
                sweep_header.find("motor_type") != std::string::npos &&
                sweep_header.find("pwm_mode") != std::string::npos,
                "sweep CSV exposes operating inputs, motor families and PWM modes");
        std::ifstream initial_sweep_file(sweep_path);
        const std::string first_sweep((std::istreambuf_iterator<char>(initial_sweep_file)),
                                      std::istreambuf_iterator<char>());
        initial_sweep_file.close();
        sweep_file.close();
        spectrum_file.close();
        svg_file.close();
        const auto repeat_rows = ptm::write_acoustic_parameter_sweep_csv(
            sweep_path, profile, {10.0, 20.0}, {0.5, 1.0});
        std::ifstream repeated_sweep_file(sweep_path);
        const std::string second_sweep((std::istreambuf_iterator<char>(repeated_sweep_file)),
                                       std::istreambuf_iterator<char>());
        require(repeat_rows == sweep_rows && first_sweep == second_sweep,
                "parameter sweep output is deterministic");
        repeated_sweep_file.close();
        std::filesystem::remove(spectrum_path);
        std::filesystem::remove(sweep_path);
        std::filesystem::remove(svg_path);

        std::cout << "Phase 2 Stage 2 acoustics/diagnostics/sweep tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "PHASE 2 STAGE 1 TEST FAILURE: " << error.what() << '\n';
        return 1;
    }
}
