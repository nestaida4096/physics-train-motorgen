#pragma once
#include "ptm/acoustic_model.hpp"
#include <cstdint>
#include <filesystem>
#include <vector>

namespace ptm {

struct PcmRenderConfig {
    std::uint32_t sample_rate_hz{48000};
    double duration_seconds{2.0};
    double gain{0.05};
    double peak_ceiling{0.95};
    double fade_in_seconds{0.01};
    double fade_out_seconds{0.02};
    std::uint16_t bits_per_sample{24};
    bool prevent_clipping{true};
};

struct PcmAudio {
    std::uint32_t sample_rate_hz{48000};
    std::uint16_t channels{2};
    std::uint16_t bits_per_sample{24};
    std::vector<std::int32_t> interleaved_samples;
    double peak_before_gain{0.0};
    double peak_after_gain{0.0};
    double applied_gain{0.0};
    std::uint64_t clipped_samples{0};
};

[[nodiscard]] PcmAudio render_stereo_pcm(
    const std::vector<CabinSpectralLine>& lines,
    const PcmRenderConfig& config = {});

void write_pcm_wav(const std::filesystem::path& path, const PcmAudio& audio);

} // namespace ptm
