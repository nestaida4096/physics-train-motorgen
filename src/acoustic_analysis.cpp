#include "ptm/acoustic_analysis.hpp"
#include "ptm/electrical_model.hpp"
#include <algorithm>
#include <fstream>
#include <cmath>
#include <iomanip>
#include <stdexcept>

namespace ptm {
namespace {
void check_stream(const std::ofstream& out, const std::filesystem::path& path) {
    if (!out) throw std::runtime_error("cannot open output file: " + path.string());
}
const char* motor_name(MotorType type) {
    return type == MotorType::Induction ? "induction" : "pmsm";
}
const char* pwm_name(PwmMode mode) {
    switch (mode) {
        case PwmMode::Sinusoidal: return "sinusoidal";
        case PwmMode::Asynchronous: return "asynchronous";
        case PwmMode::Synchronous: return "synchronous";
        case PwmMode::Overmodulation: return "overmodulation";
        case PwmMode::OnePulse: return "one-pulse";
    }
    return "unknown";
}
}
void write_acoustic_spectrum_csv(const std::filesystem::path& path,
                                 const std::vector<CabinSpectralLine>& lines) {
    std::ofstream out(path);
    check_stream(out, path);
    out << "frequency_hz,source,force_n,motor_displacement_m,bogie_displacement_m,body_displacement_m,"
           "cabin_pressure_pa,left_pressure_pa,right_pressure_pa,left_spl_db,right_spl_db,"
           "left_reflection_gain,right_reflection_gain,left_phase_rad,right_phase_rad\n";
    out << std::setprecision(12);
    for (const auto& line : lines)
        out << line.frequency_hz << ',' << line.source_label << ',' << line.electromagnetic_force_n << ','
            << line.motor_displacement_m << ',' << line.bogie_displacement_m << ','
            << line.body_displacement_m << ',' << line.cabin_pressure_pa << ','
            << line.left_pressure_amplitude_pa << ',' << line.right_pressure_amplitude_pa << ','
            << line.left_spl_db << ',' << line.right_spl_db << ','
            << line.reflection_gain_left << ',' << line.reflection_gain_right << ','
            << line.left_phase_rad << ',' << line.right_phase_rad << '\n';
    if (!out) throw std::runtime_error("failed while writing output file: " + path.string());
}

void write_acoustic_spectrum_svg(const std::filesystem::path& path,
                                 const std::vector<CabinSpectralLine>& lines) {
    std::ofstream out(path);
    check_stream(out, path);
    if (lines.empty()) throw std::invalid_argument("cannot visualize an empty acoustic spectrum");
    double min_f = lines.front().frequency_hz, max_f = min_f;
    double min_spl = lines.front().left_spl_db, max_spl = min_spl;
    for (const auto& line : lines) {
        min_f = std::min(min_f, line.frequency_hz);
        max_f = std::max(max_f, line.frequency_hz);
        min_spl = std::min({min_spl, line.left_spl_db, line.right_spl_db});
        max_spl = std::max({max_spl, line.left_spl_db, line.right_spl_db});
    }
    if (min_f <= 0.0) throw std::invalid_argument("spectrum frequencies must be positive for logarithmic visualization");
    if (max_f <= min_f) max_f = min_f * 1.01;
    if (max_spl <= min_spl) max_spl = min_spl + 1.0;
    const double x0 = 76.0, y0 = 430.0, width = 850.0, height = 350.0;
    const double log_min = std::log10(min_f), log_max = std::log10(max_f);
    const double y_min = min_spl - 3.0, y_max = max_spl + 3.0;
    auto x = [&](double f) { return x0 + width * (std::log10(f) - log_min) / (log_max - log_min); };
    auto y = [&](double spl) { return y0 - height * (spl - y_min) / (y_max - y_min); };
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1000\" height=\"520\" viewBox=\"0 0 1000 520\">\n"
        << "<rect width=\"1000\" height=\"520\" fill=\"white\"/>\n"
        << "<text x=\"500\" y=\"30\" text-anchor=\"middle\" font-family=\"sans-serif\" font-size=\"20\">Cabin spectral-line SPL</text>\n"
        << "<path d=\"M76 80 V430 H926\" fill=\"none\" stroke=\"#222\" stroke-width=\"1.5\"/>\n"
        << "<text x=\"500\" y=\"495\" text-anchor=\"middle\" font-family=\"sans-serif\">Frequency (Hz, logarithmic)</text>\n"
        << "<text x=\"20\" y=\"255\" transform=\"rotate(-90 20 255)\" text-anchor=\"middle\" font-family=\"sans-serif\">SPL per spectral line (dB re 20 µPa)</text>\n";
    for (int tick = 0; tick <= 4; ++tick) {
        const double spl = y_min + (y_max-y_min) * static_cast<double>(tick) / 4.0;
        const double py = y(spl);
        out << "<path d=\"M76 " << py << " H926\" stroke=\"#ddd\"/>"
            << "<text x=\"68\" y=\"" << py+4.0 << "\" text-anchor=\"end\" font-family=\"sans-serif\" font-size=\"11\">"
            << spl << "</text>\n";
    }
    for (const auto& line : lines) {
        out << "<circle cx=\"" << x(line.frequency_hz) << "\" cy=\"" << y(line.left_spl_db)
            << "\" r=\"3.2\" fill=\"#1769aa\"/>\n"
            << "<rect x=\"" << x(line.frequency_hz)-2.8 << "\" y=\"" << y(line.right_spl_db)-2.8
            << "\" width=\"5.6\" height=\"5.6\" fill=\"#c45a24\"/>\n";
    }
    out << "<circle cx=\"760\" cy=\"55\" r=\"4\" fill=\"#1769aa\"/><text x=\"770\" y=\"59\" font-family=\"sans-serif\" font-size=\"12\">Left ear</text>"
        << "<rect x=\"850\" y=\"51\" width=\"8\" height=\"8\" fill=\"#c45a24\"/><text x=\"864\" y=\"59\" font-family=\"sans-serif\" font-size=\"12\">Right ear</text>\n"
        << "</svg>\n";
    if (!out) throw std::runtime_error("failed while writing output file: " + path.string());
}

std::size_t write_acoustic_parameter_sweep_csv(
    const std::filesystem::path& path, const VehicleProfile& profile,
    const std::vector<double>& speeds_mps, const std::vector<double>& notches,
    const std::vector<MotorType>& motor_types, const std::vector<PwmMode>& pwm_modes) {
    std::ofstream out(path);
    check_stream(out, path);
    out << "motor_type,pwm_mode,speed_mps,notch,frequency_hz,source,pressure_pa,left_spl_db,right_spl_db\n";
    out << std::setprecision(12);
    std::size_t rows = 0;
    for (const auto type : motor_types) {
        for (const auto pwm : pwm_modes) {
            auto variant = profile;
            variant.motor.type = type;
            variant.inverter.pwm_mode = pwm;
            const ElectricalModel electrical_model(variant);
            const AcousticModel acoustic_model;
            for (double speed : speeds_mps) {
                for (double notch : notches) {
                    if (!std::isfinite(speed) || speed < 0.0 || !std::isfinite(notch) ||
                        notch < 0.0 || notch > 1.0)
                        throw std::invalid_argument("sweep speed must be finite/nonnegative and notch must be in [0,1]");
                    const auto electrical = electrical_model.evaluate(
                        {speed, 0.0, notch, OperatingMode::Motoring}, 0.01);
                    const auto lines = acoustic_model.evaluate(electrical, variant.motor, variant.inverter);
                    for (const auto& line : lines) {
                        out << motor_name(type) << ',' << pwm_name(pwm) << ',' << speed << ',' << notch << ','
                            << line.frequency_hz << ',' << line.source_label << ','
                            << line.cabin_pressure_pa << ',' << line.left_spl_db << ','
                            << line.right_spl_db << '\n';
                        ++rows;
                    }
                }
            }
        }
    }
    if (!out) throw std::runtime_error("failed while writing sweep file: " + path.string());
    return rows;
}
}
