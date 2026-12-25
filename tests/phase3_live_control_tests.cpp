#include "ptm/live_control.hpp"
#include <iostream>
#include <stdexcept>
static void require(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
int main() {
    try {
        ptm::LiveControlState state;
        state = ptm::parse_live_control("master=P5", state);
        auto command = ptm::live_master_command(state);
        require(command.action == ptm::MasterControllerAction::Power && command.demand == 1.0,
                "P5 master command parsed");
        state = ptm::parse_live_control("master=B4", state);
        command = ptm::live_master_command(state);
        require(command.action == ptm::MasterControllerAction::ServiceBrake &&
                command.demand == 0.5, "B4 master command parsed");
        bool rejected = false;
        try { (void)ptm::parse_live_control("master=P5", state); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "service-brake to power transition requires neutral");
        state = ptm::parse_live_control("master=EB", state);
        command = ptm::live_master_command(state);
        require(command.action == ptm::MasterControllerAction::EmergencyBrake,
                "EB master command parsed");
        rejected = false;
        try { (void)ptm::parse_live_control("master=B8", state); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "emergency brake latch requires neutral reset");
        state = ptm::parse_live_control("master=N", state);
        require(ptm::live_master_command(state).action == ptm::MasterControllerAction::Neutral,
                "neutral master command parsed");
        state = ptm::parse_live_control("master=P5", state);
        require(ptm::live_master_command(state).action == ptm::MasterControllerAction::Power,
                "neutral reset permits traction");

        rejected = false;
        try { (void)ptm::parse_live_control("master=P6", state); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "unknown master position rejected");
        rejected = false;
        try { (void)ptm::parse_live_control("speed=42.5", state); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "direct speed assignment rejected");
        rejected = false;
        try { (void)ptm::parse_live_control("accel=0.5", state); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "direct acceleration assignment rejected");

        state = ptm::parse_live_control("pwm_mode=synchronous carrier=4800 pulse_ratio=21", state);
        require(state.pwm_mode == ptm::PwmMode::Synchronous &&
                state.carrier_frequency_hz == 4800.0 && state.pulse_ratio == 21,
                "console PWM controls parsed");
        auto invalid_pwm = state;
        invalid_pwm.carrier_frequency_hz = 20000.0;
        rejected = false;
        try { ptm::validate_live_control(invalid_pwm); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "out-of-range carrier frequency rejected");
        invalid_pwm = state;
        invalid_pwm.pulse_ratio = 8;
        rejected = false;
        try { ptm::validate_live_control(invalid_pwm); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "even synchronous pulse ratio rejected");
        std::cout << "Phase 3 live control tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Phase 3 live control test failure: " << error.what() << '\n';
        return 1;
    }
}
