#pragma once
#include "ptm/master_controller.hpp"
#include "ptm/types.hpp"

namespace ptm {

struct VehicleMotionState {
    double time_seconds{};
    double speed_mps{};
    double acceleration_mps2{};
    double tractive_force_n{};
    double electric_brake_force_n{};
    double mechanical_brake_force_n{};
    double resistance_force_n{};
    double net_force_n{};
};

class VehicleDynamics {
public:
    explicit VehicleDynamics(VehicleProfile profile, double initial_speed_mps = 0.0);
    [[nodiscard]] const VehicleMotionState& state() const noexcept { return state_; }
    [[nodiscard]] VehicleMotionState step(const MasterControllerCommand& command, double dt_seconds);
private:
    VehicleProfile profile_;
    VehicleMotionState state_{};
};

} // namespace ptm
