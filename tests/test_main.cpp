#include "ptm/electrical_model.hpp"
#include "ptm/profile.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

static void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}
int main() {
    try {
        ptm::VehicleProfile p;
        ptm::validate_profile(p);
        ptm::ElectricalModel model(p);
        const auto moving = model.evaluate({20.0, 0.0, 0.5, ptm::OperatingMode::Motoring}, 0.0);
        require(moving.electrical_frequency_hz > 0.0, "frequency must rise with speed");
        require(moving.estimated_current_rms_a > 0.0, "motoring current must be positive");
        const auto coast = model.evaluate({20.0, 0.0, 0.0, ptm::OperatingMode::Coast}, 0.0);
        require(coast.estimated_current_rms_a == 0.0, "coast current must be zero");
        const auto brake = model.evaluate({20.0, 0.0, 0.5, ptm::OperatingMode::ElectricBraking}, 0.0);
        require(brake.estimated_torque_nm < 0.0, "braking torque must be negative");
        bool rejected = false;
        try { model.evaluate({20.0, 0.0, 1.2, ptm::OperatingMode::Motoring}, 0.0); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "invalid notch must be rejected");
        p.inverter.levels = 4;
        rejected = false;
        try { ptm::validate_profile(p); } catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "invalid inverter levels must be rejected");
        std::cout << "All Phase 1 foundation tests passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "TEST FAILURE: " << e.what() << '\n';
        return 1;
    }
}
