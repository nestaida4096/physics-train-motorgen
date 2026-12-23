#pragma once
#include "ptm/acoustic_model.hpp"
#include "ptm/types.hpp"
#include <filesystem>
#include <vector>

namespace ptm {
void write_acoustic_spectrum_csv(const std::filesystem::path& path,
                                 const std::vector<CabinSpectralLine>& lines);
void write_acoustic_spectrum_svg(const std::filesystem::path& path,
                                 const std::vector<CabinSpectralLine>& lines);
std::size_t write_acoustic_parameter_sweep_csv(
    const std::filesystem::path& path, const VehicleProfile& profile,
    const std::vector<double>& speeds_mps, const std::vector<double>& notches,
    const std::vector<MotorType>& motor_types = {MotorType::Induction, MotorType::Pmsm},
    const std::vector<PwmMode>& pwm_modes = {PwmMode::Sinusoidal, PwmMode::Asynchronous,
        PwmMode::Synchronous, PwmMode::Overmodulation, PwmMode::OnePulse});
}
