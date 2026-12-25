#pragma once
#include "ptm/types.hpp"
#include <cmath>
#include <stdexcept>

namespace ptm {

// Generic starter schedule. Thresholds are assumptions for tool/testing only,
// not calibrated data for any particular train.
struct PwmSchedule {
    double asynchronous_to_synchronous_hz{12.0};
    double synchronous_to_one_pulse_hz{75.0};
    double hysteresis_hz{1.0};
    double asynchronous_carrier_hz{900.0};
    int synchronous_pulse_ratio{15};
};

struct PwmScheduleState {
    PwmMode mode{PwmMode::Asynchronous};
    double carrier_frequency_hz{900.0};
    int pulse_ratio{15};
};

inline void validate_pwm_schedule(const PwmSchedule& s) {
    if (!std::isfinite(s.asynchronous_to_synchronous_hz) ||
        !std::isfinite(s.synchronous_to_one_pulse_hz) ||
        !std::isfinite(s.hysteresis_hz) ||
        !std::isfinite(s.asynchronous_carrier_hz) ||
        s.asynchronous_to_synchronous_hz <= 0.0 ||
        s.synchronous_to_one_pulse_hz <= s.asynchronous_to_synchronous_hz ||
        s.hysteresis_hz < 0.0 ||
        2.0 * s.hysteresis_hz >= (s.synchronous_to_one_pulse_hz - s.asynchronous_to_synchronous_hz) ||
        s.asynchronous_carrier_hz < 300.0 || s.asynchronous_carrier_hz > 12000.0 ||
        s.synchronous_pulse_ratio < 3 || s.synchronous_pulse_ratio > 31 ||
        (s.synchronous_pulse_ratio % 2) == 0)
        throw std::invalid_argument("invalid PWM schedule thresholds, hysteresis, carrier or odd pulse ratio");
}

inline PwmScheduleState select_pwm_schedule(const PwmSchedule& s, double electrical_frequency_hz,
                                             PwmMode previous = PwmMode::Asynchronous) {
    validate_pwm_schedule(s);
    if (!std::isfinite(electrical_frequency_hz) || electrical_frequency_hz < 0.0)
        throw std::invalid_argument("electrical frequency must be finite and non-negative");
    PwmMode mode = previous;
    const double a = s.asynchronous_to_synchronous_hz;
    const double b = s.synchronous_to_one_pulse_hz;
    const double h = s.hysteresis_hz;
    if (previous == PwmMode::Asynchronous) {
        if (electrical_frequency_hz >= a + h) mode = PwmMode::Synchronous;
    } else if (previous == PwmMode::Synchronous) {
        if (electrical_frequency_hz <= a - h) mode = PwmMode::Asynchronous;
        else if (electrical_frequency_hz >= b + h) mode = PwmMode::OnePulse;
    } else if (previous == PwmMode::OnePulse) {
        if (electrical_frequency_hz <= b - h) mode = PwmMode::Synchronous;
    } else {
        mode = electrical_frequency_hz < a ? PwmMode::Asynchronous :
               (electrical_frequency_hz < b ? PwmMode::Synchronous : PwmMode::OnePulse);
    }
    const double carrier = mode == PwmMode::Asynchronous ? s.asynchronous_carrier_hz :
                           mode == PwmMode::Synchronous ? electrical_frequency_hz * s.synchronous_pulse_ratio : 0.0;
    return {mode, carrier, s.synchronous_pulse_ratio};
}

} // namespace ptm
