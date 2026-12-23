#pragma once
#include "ptm/types.hpp"

namespace ptm {
class ElectricalModel {
public:
    explicit ElectricalModel(VehicleProfile profile);
    [[nodiscard]] ElectricalState evaluate(const OperatingPoint& input, double time_seconds) const;
private:
    VehicleProfile profile_;
};
}
