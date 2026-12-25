#pragma once
#include "ptm/acoustic_model.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace ptm {

struct StreamingPcmDiagnostics {
    double peak{0.0};
    double rms{0.0};
    double max_sample_jump{0.0};
    double max_delta_jump{0.0};
    std::uint64_t non_finite_samples{0};
};

class StreamingPcmRenderer {
public:
    explicit StreamingPcmRenderer(std::uint32_t sample_rate_hz = 48000, double gain = 0.05);
    [[nodiscard]] std::vector<std::array<float, 2>> render(
        const std::vector<CabinSpectralLine>& lines, std::size_t frame_count);
    [[nodiscard]] const StreamingPcmDiagnostics& diagnostics() const noexcept { return diagnostics_; }
    void reset() noexcept;
private:
    struct SourceState {
        double frequency_hz{0.0};
        double frequency_slope_hz_per_second{0.0};
        double left_phase_rad{0.0};
        double right_phase_rad{0.0};
        double left_amplitude{0.0};
        double right_amplitude{0.0};
        double target_left_amplitude{0.0};
        double target_right_amplitude{0.0};
        double target_frequency_hz{0.0};
        double target_frequency_slope_hz_per_second{0.0};
        std::uint64_t inactive_frames{0};
        bool initialized{false};
        bool present{false};
    };
    std::uint32_t sample_rate_hz_;
    double gain_;
    std::unordered_map<std::string, SourceState> sources_;
    StreamingPcmDiagnostics diagnostics_{};
    double previous_left_{0.0};
    double previous_right_{0.0};
    double previous_left_delta_{0.0};
    double previous_right_delta_{0.0};
    bool has_previous_sample_{false};
};

} // namespace ptm
