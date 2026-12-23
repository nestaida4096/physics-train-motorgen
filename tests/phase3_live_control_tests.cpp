#include "ptm/live_control.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
static void require(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
int main() {
    try {
        ptm::LiveControlState state;
        state = ptm::parse_live_control("speed=42.5 accel=0.6 notch=0.8 mode=motoring", state);
        require(std::abs(state.vehicle_speed_mps - 42.5) < 1e-9, "speed command parsed");
        require(std::abs(state.acceleration_mps2 - 0.6) < 1e-9, "acceleration command parsed");
        require(std::abs(state.notch - 0.8) < 1e-9, "notch command parsed");
        state = ptm::parse_live_control("mode=brake notch=0.4", state);
        require(state.mode == ptm::OperatingMode::ElectricBraking, "brake mode parsed");
        require(std::abs(state.vehicle_speed_mps - 42.5) < 1e-9, "partial update preserves other controls");
        state = ptm::parse_live_control("mode=coast notch=0", state);
        require(state.mode == ptm::OperatingMode::Coast, "coast mode parsed");
        bool rejected = false;
        try { (void)ptm::parse_live_control("speed=151", state); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "out-of-range speed rejected");
        rejected = false;
        try { (void)ptm::parse_live_control("mode=unknown", state); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "unknown mode rejected");
        rejected = false;
        try { (void)ptm::parse_live_control("notch=nan", state); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "non-finite control rejected");
        std::cout << "Phase 3 live control tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Phase 3 live control test failure: " << error.what() << '\n';
        return 1;
    }
}
