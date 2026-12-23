#include "ptm/electrical_model.hpp"
#include "ptm/profile.hpp"
#include <exception>
#include <iostream>

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: ptm_simulate <profile.json>\n";
        return 2;
    }
    try {
        const auto profile = ptm::load_profile(argv[1]);
        const ptm::ElectricalModel model(profile);
        const auto state = model.evaluate({20.0, 0.0, 0.7, ptm::OperatingMode::Motoring}, 0.01);
        std::cout << "profile=" << profile.name
                  << " electrical_frequency_hz=" << state.electrical_frequency_hz
                  << " line_voltage_rms_v=" << state.fundamental_line_voltage_rms_v
                  << " estimated_torque_nm=" << state.estimated_torque_nm << '\n';
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << '\n';
        return 1;
    }
}
