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
        const auto moving = model.evaluate({20.0, 0.0, 0.5, ptm::OperatingMode::Motoring}, 0.0001);
        require(moving.electrical_frequency_hz > 0.0, "frequency must rise with speed");
        require(moving.estimated_current_rms_a > 0.0, "induction current must be positive");
        require(moving.estimated_torque_nm > 0.0, "induction motoring torque must be positive");
        require(moving.estimated_slip > 0.0 && moving.estimated_slip < 1.0, "induction slip must be physical");
        require(std::abs(moving.phase_voltage_v[0] + moving.phase_voltage_v[1] + moving.phase_voltage_v[2]) < 1e-9,
                "phase voltages must be zero-sequence free");
        for (int state : moving.phase_switch_state) require(state == -1 || state == 1, "two-level state must be +/-1");
        const auto coast = model.evaluate({20.0, 0.0, 0.0, ptm::OperatingMode::Coast}, 0.0001);
        require(coast.estimated_current_rms_a == 0.0 && coast.estimated_torque_nm == 0.0, "coast output must be zero");
        const auto brake = model.evaluate({20.0, 0.0, 0.5, ptm::OperatingMode::ElectricBraking}, 0.0001);
        require(brake.estimated_torque_nm < 0.0, "braking torque must be negative");
        p.motor.type = ptm::MotorType::Pmsm;
        ptm::ElectricalModel pmsm(p);
        const auto synchronous = pmsm.evaluate({20.0, 0.0, 0.5, ptm::OperatingMode::Motoring}, 0.0001);
        require(synchronous.estimated_torque_nm > 0.0 && synchronous.estimated_current_rms_a > 0.0,
                "PMSM dq approximation must produce positive motoring output");
        require(synchronous.estimated_slip == 0.0, "PMSM has no induction slip");
        p.inverter.levels = 3;
        ptm::ElectricalModel three_level(p);
        const auto npc = three_level.evaluate({20.0, 0.0, 0.7, ptm::OperatingMode::Motoring}, 0.0001);
        for (int state : npc.phase_switch_state) require(state >= -1 && state <= 1, "three-level state must be -1/0/+1");
        bool rejected = false;
        try { model.evaluate({20.0, 0.0, 1.2, ptm::OperatingMode::Motoring}, 0.0); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "invalid notch must be rejected");
        p.inverter.levels = 4;
        rejected = false;
        try { ptm::validate_profile(p); } catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "invalid inverter levels must be rejected");
        std::cout << "All Phase 1 electrical model tests passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "TEST FAILURE: " << e.what() << '\n';
        return 1;
    }
}
