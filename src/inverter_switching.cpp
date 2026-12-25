#include "ptm/inverter_switching.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ptm {
namespace {
double triangle_carrier(double time, double frequency) {
    const double cycle = time * frequency - std::floor(time * frequency);
    return cycle < 0.5 ? 1.0 - 4.0 * cycle : -1.0 + 4.0 * (cycle - 0.5);
}

struct Leg {
    bool upper{false};
    bool lower{false};
    bool in_dead_time{false};
    double dead_until{0.0};
};
} // namespace

TwoLevelInverter::TwoLevelInverter(InverterSwitchingConfig config) : config_(config) {
    if (!std::isfinite(config_.dc_link_voltage_v) || config_.dc_link_voltage_v <= 0.0 ||
        !std::isfinite(config_.carrier_frequency_hz) || config_.carrier_frequency_hz <= 0.0 ||
        !std::isfinite(config_.dead_time_seconds) || config_.dead_time_seconds < 0.0) {
        throw std::invalid_argument("invalid two-level inverter configuration");
    }
}

InverterSwitchingResult TwoLevelInverter::simulate(
    const std::vector<std::array<double, 3>>& modulation,
    const std::vector<std::array<double, 3>>& phase_current_a,
    double sample_period_seconds,
    double start_time_seconds) const {
    if (modulation.size() != phase_current_a.size() ||
        !std::isfinite(sample_period_seconds) || sample_period_seconds <= 0.0 ||
        !std::isfinite(start_time_seconds) || start_time_seconds < 0.0) {
        throw std::invalid_argument("invalid switching simulation inputs");
    }

    InverterSwitchingResult result;
    result.samples.reserve(modulation.size());
    std::array<Leg, 3> legs{};

    const auto add_event = [&](double time, std::size_t phase, bool upper, bool on) {
        result.gate_events.push_back({time, phase, upper, on});
    };

    for (std::size_t index = 0; index < modulation.size(); ++index) {
        const double time = start_time_seconds + static_cast<double>(index) * sample_period_seconds;
        const double carrier = triangle_carrier(time, config_.carrier_frequency_hz);
        InverterSwitchingSample sample;
        sample.time_seconds = time;

        for (std::size_t phase = 0; phase < 3; ++phase) {
            const double reference = modulation[index][phase];
            const double current = phase_current_a[index][phase];
            if (!std::isfinite(reference) || reference < -1.0 || reference > 1.0 ||
                !std::isfinite(current)) {
                throw std::invalid_argument("modulation must be in [-1,1] and phase current finite");
            }

            const bool want_upper = reference >= carrier;
            auto& leg = legs[phase];

            if (leg.in_dead_time) {
                if (time + sample_period_seconds * 1.0e-9 >= leg.dead_until) {
                    leg.in_dead_time = false;
                    if (want_upper) {
                        leg.upper = true;
                        add_event(time, phase, true, true);
                    } else {
                        leg.lower = true;
                        add_event(time, phase, false, true);
                    }
                }
            } else if ((want_upper && !leg.upper) || (!want_upper && !leg.lower)) {
                if (leg.upper) {
                    leg.upper = false;
                    add_event(time, phase, true, false);
                }
                if (leg.lower) {
                    leg.lower = false;
                    add_event(time, phase, false, false);
                }
                if (config_.dead_time_seconds > 0.0) {
                    leg.in_dead_time = true;
                    leg.dead_until = time + config_.dead_time_seconds;
                } else if (want_upper) {
                    leg.upper = true;
                    add_event(time, phase, true, true);
                } else {
                    leg.lower = true;
                    add_event(time, phase, false, true);
                }
            }

            sample.upper_gate_on[phase] = leg.upper;
            sample.lower_gate_on[phase] = leg.lower;

            // During dead time, the freewheel diode clamps the pole according
            // to the defined positive-current direction (inverter -> motor).
            const double pole_state = leg.upper ? 1.0 :
                (leg.lower ? -1.0 : (current >= 0.0 ? -1.0 : 1.0));
            sample.pole_voltage_v[phase] = pole_state * config_.dc_link_voltage_v / 2.0;
        }

        const double common_mode = (sample.pole_voltage_v[0] +
                                    sample.pole_voltage_v[1] +
                                    sample.pole_voltage_v[2]) / 3.0;
        for (std::size_t phase = 0; phase < 3; ++phase)
            sample.phase_voltage_v[phase] = sample.pole_voltage_v[phase] - common_mode;
        sample.line_voltage_v = {
            sample.pole_voltage_v[0] - sample.pole_voltage_v[1],
            sample.pole_voltage_v[1] - sample.pole_voltage_v[2],
            sample.pole_voltage_v[2] - sample.pole_voltage_v[0]
        };
        result.samples.push_back(sample);
    }
    return result;
}

} // namespace ptm
