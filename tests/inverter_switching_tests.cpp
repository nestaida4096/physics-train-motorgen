#include "ptm/inverter_switching.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

static void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

int main() {
    try {
        constexpr double dt = 1.0e-6;
        constexpr std::size_t count = 20000;
        std::vector<std::array<double, 3>> modulation(count, {0.35, -0.15, -0.20});
        std::vector<std::array<double, 3>> currents(count, {10.0, -5.0, -5.0});
        ptm::TwoLevelInverter inverter({1200.0, 1000.0, 3.0e-6});
        const auto result = inverter.simulate(modulation, currents, dt);
        check(result.samples.size() == count, "sample count");
        check(!result.gate_events.empty(), "gate events must be emitted");

        std::size_t upper_a = 0;
        std::size_t dead_samples = 0;
        for (const auto& sample : result.samples) {
            for (std::size_t phase = 0; phase < 3; ++phase) {
                check(!(sample.upper_gate_on[phase] && sample.lower_gate_on[phase]),
                      "shoot-through: complementary gates overlap");
                if (phase == 0 && sample.upper_gate_on[phase]) ++upper_a;
                if (!sample.upper_gate_on[phase] && !sample.lower_gate_on[phase]) ++dead_samples;
            }
            check(std::abs(sample.phase_voltage_v[0] + sample.phase_voltage_v[1] +
                           sample.phase_voltage_v[2]) < 1.0e-8, "phase voltage common-mode sum");
            check(std::abs(sample.line_voltage_v[0] + sample.line_voltage_v[1] +
                           sample.line_voltage_v[2]) < 1.0e-8, "line voltage loop sum");
        }
        check(upper_a > count / 2 && upper_a < count, "modulation duty should affect upper gate occupancy");
        check(dead_samples > 0, "dead-time intervals must be represented");

        bool rejected = false;
        try {
            (void)inverter.simulate({{1.1, 0.0, 0.0}}, {{0.0, 0.0, 0.0}}, dt);
        } catch (const std::invalid_argument&) { rejected = true; }
        check(rejected, "out-of-range modulation must be rejected");

        std::cout << "Two-level inverter switching tests passed; samples=" << count
                  << " gate_events=" << result.gate_events.size()
                  << " dead_time_samples=" << dead_samples << "\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "INVERTER SWITCHING TEST FAILURE: " << error.what() << "\n";
        return 1;
    }
}
