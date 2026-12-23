#pragma once
#include "ptm/types.hpp"
#include <string>
#include <vector>

namespace ptm {

struct StructuralMode {
    double natural_frequency_hz{0.0};
    double damping_ratio{0.02};
    double modal_gain{1.0};
};

struct TransferFunctionPoint {
    double frequency_hz{0.0};
    double magnitude{1.0};
    double phase_rad{0.0};
};

enum class AcousticSourceKind { Electromagnetic, GearMesh, Bearing, CoolingFan };

struct AcousticConfig {
    double effective_airgap_area_m2{0.12};
    double pwm_force_ratio{0.08};
    double motor_static_m_per_n{2.0e-7};
    double bogie_static_gain{0.18};
    double body_static_gain{0.35};
    double cabin_static_pa_per_m{18.0};
    double left_gain{1.0};
    double right_gain{0.96};
    double left_delay_seconds{0.0};
    double right_delay_seconds{0.00018};

    std::vector<int> electromagnetic_force_orders{2, 4, 6, 12};
    double slot_pass_ratio{0.035};
    int stator_slot_count{36};
    int rotor_bar_count{28};
    std::vector<int> pwm_carrier_orders{1, 2};
    double pwm_harmonic_decay{0.35};

    int gear_mesh_teeth{64};
    double gear_mesh_force_ratio{0.025};
    double bearing_order{3.2};
    double bearing_force_ratio{0.012};
    int fan_blade_count{7};
    double fan_speed_ratio{0.85};
    double fan_force_ratio{0.008};

    // Rectangular cabin geometry, metres. Coordinates are measured from one corner.
    double cabin_length_m{20.0};
    double cabin_width_m{2.8};
    double cabin_height_m{2.3};
    double source_x_m{3.0};
    double source_y_m{0.55};
    double source_z_m{0.65};
    double listener_x_m{10.0};
    double listener_y_m{1.4};
    double listener_z_m{1.15};
    double ear_spacing_m{0.18};
    double wall_pressure_reflection{0.55};
    double floor_pressure_reflection{0.45};
    double ceiling_pressure_reflection{0.40};
    bool include_first_order_reflections{true};
    double sound_speed_mps{343.0};

    std::vector<StructuralMode> motor_modes{{120.0, 0.035, 2.8}, {430.0, 0.025, 1.4}};
    std::vector<StructuralMode> bogie_modes{{72.0, 0.045, 1.8}};
    std::vector<StructuralMode> body_modes{{38.0, 0.035, 2.2}, {155.0, 0.04, 1.2}};
    std::vector<StructuralMode> cabin_modes{{95.0, 0.08, 1.5}, {260.0, 0.10, 0.8}};

    std::vector<TransferFunctionPoint> motor_transfer;
    std::vector<TransferFunctionPoint> bogie_transfer;
    std::vector<TransferFunctionPoint> body_transfer;
    std::vector<TransferFunctionPoint> cabin_transfer;
    bool transfer_data_is_measured{false};
    std::string transfer_data_provenance;
};

struct CabinSpectralLine {
    double frequency_hz{0.0};
    AcousticSourceKind source_kind{AcousticSourceKind::Electromagnetic};
    std::string source_label;
    double electromagnetic_force_n{0.0};
    double motor_displacement_m{0.0};
    double bogie_displacement_m{0.0};
    double body_displacement_m{0.0};
    double cabin_pressure_pa{0.0};
    double left_pressure_amplitude_pa{0.0};
    double right_pressure_amplitude_pa{0.0};
    double left_phase_rad{0.0};
    double right_phase_rad{0.0};
    double left_spl_db{0.0};
    double right_spl_db{0.0};
    double reflection_gain_left{1.0};
    double reflection_gain_right{1.0};
    // Linear frequency ramp within one rendered block (Hz/s); zero for static spectra.
    double frequency_slope_hz_per_second{0.0};
};

class AcousticModel {
public:
    explicit AcousticModel(AcousticConfig config = {});
    [[nodiscard]] std::vector<CabinSpectralLine> evaluate(
        const ElectricalState& electrical,
        const MotorConfig& motor,
        const InverterConfig& inverter) const;
private:
    AcousticConfig config_;
};

} // namespace ptm
