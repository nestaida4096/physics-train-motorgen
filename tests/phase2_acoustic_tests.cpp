#include "ptm/acoustic_model.hpp"
#include "ptm/acoustic_analysis.hpp"
#include "ptm/electrical_model.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <filesystem>
#include <fstream>
#include <string>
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

        const auto repeat = acoustic.evaluate(electrical, profile.motor, profile.inverter);
        require(repeat.size() == lines.size(), "deterministic source count");
        for (std::size_t i = 0; i < lines.size(); ++i)
            require(repeat[i].cabin_pressure_pa == lines[i].cabin_pressure_pa, "deterministic output");

        std::cout << "Phase 2 stage 1 acoustic source/transfer tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "PHASE 2 STAGE 1 TEST FAILURE: " << error.what() << '\n';
        return 1;
    }
}
