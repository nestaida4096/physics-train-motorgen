#include "ptm/acoustic_analysis.hpp"
#include "ptm/electrical_model.hpp"
#include "ptm/profile.hpp"
#include <exception>
#include <iostream>
#include <vector>

int main(int argc, char** argv) {
    if (argc < 2 || argc > 5) {
        std::cerr << "usage: ptm_acoustic_report <profile.json> [spectrum.csv] [sweep.csv] [spectrum.svg]\n";
        return 2;
    }
    try {
        const auto profile = ptm::load_profile(argv[1]);
        const ptm::ElectricalModel electrical_model(profile);
        const auto electrical = electrical_model.evaluate(
            {20.0, 0.0, 0.7, ptm::OperatingMode::Motoring}, 0.01);
        const ptm::AcousticModel acoustic_model;
        const auto lines = acoustic_model.evaluate(electrical, profile.motor, profile.inverter);
        const std::string spectrum_path = argc >= 3 ? argv[2] : "acoustic-spectrum.csv";
        const std::string sweep_path = argc >= 4 ? argv[3] : "acoustic-sweep.csv";
        const std::string svg_path = argc >= 5 ? argv[4] : "acoustic-spectrum.svg";
        ptm::write_acoustic_spectrum_csv(spectrum_path, lines);
        ptm::write_acoustic_spectrum_svg(svg_path, lines);
        const auto rows = ptm::write_acoustic_parameter_sweep_csv(
            sweep_path, profile, {0.0, 10.0, 20.0, 40.0, 60.0, 80.0}, {0.25, 0.5, 0.75, 1.0});
        std::cout << "profile=" << profile.name << " spectral_lines=" << lines.size()
                  << " sweep_rows=" << rows << " spectrum_csv=" << spectrum_path
                  << " sweep_csv=" << sweep_path << " spectrum_svg=" << svg_path << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "acoustic report error: " << error.what() << '\n';
        return 1;
    }
}
