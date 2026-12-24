#pragma once

#include <array>
#include <cstddef>
#include <vector>

namespace ptm {

struct InverterSwitchingConfig {
    double dc_link_voltage_v{1500.0};
    double carrier_frequency_hz{900.0};
    double dead_time_seconds{2.0e-6};
};

struct InverterGateEvent {
    double time_seconds{0.0};
    std::size_t phase{0};
    bool upper_device{false};
    bool gate_on{false};
};

struct InverterSwitchingSample {
    double time_seconds{0.0};
    std::array<bool, 3> upper_gate_on{false, false, false};
    std::array<bool, 3> lower_gate_on{false, false, false};
    std::array<double, 3> pole_voltage_v{0.0, 0.0, 0.0};
    std::array<double, 3> phase_voltage_v{0.0, 0.0, 0.0};
    std::array<double, 3> line_voltage_v{0.0, 0.0, 0.0};
};

struct InverterSwitchingResult {
    std::vector<InverterSwitchingSample> samples;
    std::vector<InverterGateEvent> gate_events;
};

class TwoLevelInverter {
public:
    explicit TwoLevelInverter(InverterSwitchingConfig config);
    [[nodiscard]] InverterSwitchingResult simulate(
        const std::vector<std::array<double, 3>>& modulation,
        const std::vector<std::array<double, 3>>& phase_current_a,
        double sample_period_seconds,
        double start_time_seconds = 0.0) const;

private:
    InverterSwitchingConfig config_;
};

} // namespace ptm
