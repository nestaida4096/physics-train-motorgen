#pragma once
#include "ptm/types.hpp"
#include <filesystem>

namespace ptm {
VehicleProfile load_profile(const std::filesystem::path& path);
void validate_profile(const VehicleProfile& profile);
}
