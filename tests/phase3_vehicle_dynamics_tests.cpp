#include "ptm/vehicle_dynamics.hpp"
#include "ptm/profile.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

static void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

int main() {
    using namespace ptm;
    try {
        VehicleProfile profile;
        profile.name = "test";
        profile.wheel_diameter_m = 0.86;
        profile.gear_ratio = 6.0;
        profile.mass_kg = 200000.0;
        profile.rotating_mass_factor = 1.06;
        profile.motor_count = 4;
        profile.drive_efficiency = 0.92;
        profile.max_tractive_force_n = 180000.0;
        profile.max_service_brake_force_n = 160000.0;
        profile.max_emergency_brake_force_n = 260000.0;
        profile.davis_a_n = 2500.0;
        profile.davis_b_n_per_mps = 80.0;
        profile.davis_c_n_per_mps2 = 12.0;

        VehicleDynamics powered(profile);
        const auto p5 = master_controller_command("P5");
        const auto start = powered.step(p5, 0.1);
        require(start.speed_mps > 0.0 && start.acceleration_mps2 > 0.0,
                "P5 must accelerate the vehicle from rest");
        require(start.tractive_force_n > 0.0 && start.tractive_force_n <= profile.max_tractive_force_n,
                "traction must respect the configured force limit");

        double previous_power_acceleration = -1.0;
        for (int level = 1; level <= 5; ++level) {
            VehicleDynamics notch_test(profile, 10.0);
            const auto sample = notch_test.step(master_controller_command("P" + std::to_string(level)), 0.05);
            require(sample.acceleration_mps2 > previous_power_acceleration,
                    "power acceleration must increase monotonically from P1 through P5");
            previous_power_acceleration = sample.acceleration_mps2;
        }
        double previous_brake_deceleration = 0.0;
        for (int level = 1; level <= 8; ++level) {
            VehicleDynamics notch_test(profile, 20.0);
            const auto sample = notch_test.step(master_controller_command("B" + std::to_string(level)), 0.05);
            const double deceleration = -sample.acceleration_mps2;
            require(deceleration > previous_brake_deceleration,
                    "service-brake deceleration must increase monotonically from B1 through B8");
            previous_brake_deceleration = deceleration;
        }

        VehicleDynamics coasting(profile, 20.0);
        const auto neutral = coasting.step(master_controller_command("N"), 0.1);
        require(neutral.speed_mps < 20.0 && neutral.speed_mps > 0.0,
                "neutral must decelerate only through running resistance");
        require(neutral.tractive_force_n == 0.0 && neutral.mechanical_brake_force_n == 0.0,
                "neutral must not command traction or brake force");

        VehicleDynamics braking(profile, 20.0);
        const auto b8 = braking.step(master_controller_command("B8"), 0.1);
        require(b8.speed_mps < 20.0 && b8.electric_brake_force_n + b8.mechanical_brake_force_n > 0.0,
                "B8 must decelerate through service braking");
        require(std::abs((b8.electric_brake_force_n + b8.mechanical_brake_force_n) -
                         profile.max_service_brake_force_n) < 1e-6,
                "B8 must request maximum service braking");

        VehicleDynamics emergency(profile, 20.0);
        const auto eb = emergency.step(master_controller_command("EB"), 0.1);
        require(eb.speed_mps < b8.speed_mps && eb.mechanical_brake_force_n == profile.max_emergency_brake_force_n,
                "EB must apply emergency braking stronger than service braking");

        VehicleDynamics stopped(profile, 0.2);
        const auto stop = stopped.step(master_controller_command("EB"), 1.0);
        require(stop.speed_mps == 0.0 && stop.acceleration_mps2 == 0.0,
                "vehicle speed must not become negative");

        bool rejected = false;
        try { (void)powered.step(p5, 0.0); } catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "zero time step must be rejected");
        rejected = false;
        try { VehicleDynamics invalid(profile, -1.0); } catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "negative initial speed must be rejected");

        VehicleDynamics repeat_a(profile, 12.0), repeat_b(profile, 12.0);
        for (int i = 0; i < 100; ++i) {
            const auto a = repeat_a.step(p5, 0.02);
            const auto b = repeat_b.step(p5, 0.02);
            require(a.speed_mps == b.speed_mps && a.acceleration_mps2 == b.acceleration_mps2,
                    "dynamics integration must be deterministic");
        }
        std::cout << "Phase 3 vehicle dynamics tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Phase 3 vehicle dynamics test failure: " << error.what() << '\n';
        return 1;
    }
}
