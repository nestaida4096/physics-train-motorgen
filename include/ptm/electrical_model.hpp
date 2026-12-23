#pragma once
#include "ptm/types.hpp"
#include <vector>

namespace ptm {
struct SimulationSample {
    double time_seconds{0.0};
    ElectricalState state{};
};

class ElectricalModel {
public:
    explicit ElectricalModel(VehicleProfile profile);
    [[nodiscard]] ElectricalState evaluate(const OperatingPoint& input, double time_seconds) const;
    [[nodiscard]] std::vector<SimulationSample> simulate(
        const OperatingPoint& initial_input, double duration_seconds, double sample_period_seconds) const;
private:
    VehicleProfile profile_;
};
}
