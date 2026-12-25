#include "ptm/vehicle_dynamics.hpp"
#include "ptm/profile.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace ptm {

VehicleDynamics::VehicleDynamics(VehicleProfile profile, double initial_speed_mps)
    : profile_(std::move(profile)) {
    validate_profile(profile_);
    if (!std::isfinite(initial_speed_mps) || initial_speed_mps < 0.0 || initial_speed_mps > 150.0)
        throw std::invalid_argument("initial vehicle speed must be finite and within [0,150] m/s");
    state_.speed_mps = initial_speed_mps;
}

VehicleMotionState VehicleDynamics::step(const MasterControllerCommand& command, double dt) {
    if (!std::isfinite(dt) || dt <= 0.0 || dt > 1.0)
        throw std::invalid_argument("vehicle dynamics time step must be finite and in (0,1] seconds");
    if (!std::isfinite(command.demand) || command.demand < 0.0 || command.demand > 1.0)
        throw std::invalid_argument("master controller demand must be finite and within [0,1]");

    constexpr double gravity = 9.80665;
    const double speed = state_.speed_mps;
    const double wheel_radius = profile_.wheel_diameter_m * 0.5;
    const double motor_base_speed = 2.0 * std::numbers::pi * 1500.0 / 60.0;
    const double motor_angular_speed = speed / wheel_radius * profile_.gear_ratio;
    const double rated_motor_torque = profile_.motor.rated_power_w / motor_base_speed;
    const double torque_factor = motor_angular_speed > motor_base_speed
        ? motor_base_speed / motor_angular_speed : 1.0;
    const double wheel_force_per_motor = rated_motor_torque * torque_factor *
        profile_.gear_ratio * profile_.drive_efficiency / wheel_radius;
    const double motor_force_limit = wheel_force_per_motor * static_cast<double>(profile_.motor_count);
    const double adhesion_limit = 0.18 * profile_.mass_kg * gravity;

    double traction = 0.0;
    double electric_brake = 0.0;
    double mechanical_brake = 0.0;
    if (command.action == MasterControllerAction::Power) {
        traction = std::min({motor_force_limit * command.demand,
                             profile_.max_tractive_force_n, adhesion_limit});
    } else if (command.action == MasterControllerAction::ServiceBrake) {
        const double requested = profile_.max_service_brake_force_n * command.demand;
        electric_brake = std::min(requested, motor_force_limit * command.demand);
        mechanical_brake = requested - electric_brake;
    } else if (command.action == MasterControllerAction::EmergencyBrake) {
        mechanical_brake = profile_.max_emergency_brake_force_n * command.demand;
    } else if (command.action != MasterControllerAction::Neutral) {
        throw std::invalid_argument("unsupported master controller action");
    }

    const double resistance = profile_.davis_a_n +
        profile_.davis_b_n_per_mps * speed +
        profile_.davis_c_n_per_mps2 * speed * speed;
    const double net_force = traction - electric_brake - mechanical_brake - resistance;
    const double effective_mass = profile_.mass_kg * profile_.rotating_mass_factor;
    double acceleration = net_force / effective_mass;
    double next_speed = speed + acceleration * dt;
    if (next_speed <= 0.0) {
        next_speed = 0.0;
        if (acceleration < 0.0) acceleration = 0.0;
    }
    if (next_speed > 150.0)
        throw std::runtime_error("vehicle speed exceeded the configured simulation safety bound (150 m/s)");

    state_.time_seconds += dt;
    state_.speed_mps = next_speed;
    state_.acceleration_mps2 = acceleration;
    state_.tractive_force_n = traction;
    state_.electric_brake_force_n = electric_brake;
    state_.mechanical_brake_force_n = mechanical_brake;
    state_.resistance_force_n = resistance;
    state_.net_force_n = net_force;
    return state_;
}

} // namespace ptm
