#include "ptm/acoustic_analysis.hpp"
#include "ptm/electrical_model.hpp"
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
