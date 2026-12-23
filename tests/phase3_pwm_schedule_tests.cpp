#include "ptm/pwm_schedule.hpp"
#include <iostream>
#include <stdexcept>

int main() {
    using namespace ptm;
    try {
        const PwmSchedule schedule{};
        auto state = select_pwm_schedule(schedule, 5.0);
        if (state.mode != PwmMode::Asynchronous || state.carrier_frequency_hz != 900.0)
            throw std::runtime_error("low-speed asynchronous selection failed");
        state = select_pwm_schedule(schedule, 13.5, state.mode);
        if (state.mode != PwmMode::Synchronous || state.carrier_frequency_hz != 202.5)
            throw std::runtime_error("synchronous selection failed");
        state = select_pwm_schedule(schedule, 12.5, state.mode);
        if (state.mode != PwmMode::Synchronous)
            throw std::runtime_error("hysteresis failed near first threshold");
        state = select_pwm_schedule(schedule, 76.5, state.mode);
        if (state.mode != PwmMode::OnePulse || state.carrier_frequency_hz != 0.0)
            throw std::runtime_error("high-speed one-pulse selection failed");
        state = select_pwm_schedule(schedule, 74.5, state.mode);
        if (state.mode != PwmMode::OnePulse)
            throw std::runtime_error("hysteresis failed near second threshold");
        bool rejected = false;
        try { PwmSchedule bad{}; bad.synchronous_to_one_pulse_hz = 10.0; validate_pwm_schedule(bad); }
        catch (const std::invalid_argument&) { rejected = true; }
        if (!rejected) throw std::runtime_error("invalid schedule accepted");
        std::cout << "PWM schedule: PASS (asynchronous -> synchronous -> one-pulse, hysteresis)\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "PWM schedule: FAIL: " << e.what() << '\n';
        return 1;
    }
}
