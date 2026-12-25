#include "ptm/streaming_pcm_renderer.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace ptm {
namespace {
std::string source_key(const CabinSpectralLine& line) {
    return std::to_string(static_cast<int>(line.source_kind)) + ":" + line.source_label;
}
}

StreamingPcmRenderer::StreamingPcmRenderer(std::uint32_t sample_rate_hz, double gain)
    : sample_rate_hz_(sample_rate_hz), gain_(gain) {
    if (sample_rate_hz_ < 8000 || sample_rate_hz_ > 384000 ||
        !std::isfinite(gain_) || gain_ < 0.0 || gain_ > 16.0)
        throw std::invalid_argument("invalid streaming PCM renderer configuration");
}

void StreamingPcmRenderer::reset() noexcept {
    sources_.clear();
    diagnostics_ = {};
}

std::vector<std::array<float, 2>> StreamingPcmRenderer::render(
    const std::vector<CabinSpectralLine>& lines, std::size_t frame_count) {
    if (frame_count == 0 || frame_count > sample_rate_hz_ * 2ULL)
        throw std::invalid_argument("streaming PCM frame count must be in [1, 2 seconds]");
    for (auto& entry : sources_) entry.second.present = false;

    for (const auto& line : lines) {
        if (!std::isfinite(line.frequency_hz) || line.frequency_hz <= 0.0 ||
            !std::isfinite(line.frequency_slope_hz_per_second) ||
            !std::isfinite(line.left_pressure_amplitude_pa) ||
            !std::isfinite(line.right_pressure_amplitude_pa) ||
            line.left_pressure_amplitude_pa < 0.0 || line.right_pressure_amplitude_pa < 0.0 ||
            !std::isfinite(line.left_phase_rad) || !std::isfinite(line.right_phase_rad))
            throw std::invalid_argument("invalid spectral line supplied to streaming PCM renderer");
        auto& state = sources_[source_key(line)];
        if (!state.present && state.left_amplitude == 0.0 && state.right_amplitude == 0.0) {
            state.left_phase_rad = line.left_phase_rad;
            state.right_phase_rad = line.right_phase_rad;
        }
        state.target_frequency_hz = line.frequency_hz;
        state.target_frequency_slope_hz_per_second = line.frequency_slope_hz_per_second;
        state.target_left_amplitude = line.left_pressure_amplitude_pa;
        state.target_right_amplitude = line.right_pressure_amplitude_pa;
        state.present = true;
    }

    const auto ramp_frames = std::max<std::size_t>(1, std::min<std::size_t>(frame_count, sample_rate_hz_ / 200));
    std::vector<std::array<float, 2>> output(frame_count);
    double sum_squares = 0.0;
    double previous_left = 0.0, previous_right = 0.0;
    double previous_left_delta = 0.0, previous_right_delta = 0.0;
    diagnostics_ = {};

    for (std::size_t i = 0; i < frame_count; ++i) {
        const double t = static_cast<double>(i) / sample_rate_hz_;
        const double blend = std::min(1.0, static_cast<double>(i + 1) / ramp_frames);
        double left = 0.0, right = 0.0;
        for (auto& entry : sources_) {
            auto& s = entry.second;
            const double target_l = s.present ? s.target_left_amplitude : 0.0;
            const double target_r = s.present ? s.target_right_amplitude : 0.0;
            const double amp_l = s.left_amplitude + (target_l - s.left_amplitude) * blend;
            const double amp_r = s.right_amplitude + (target_r - s.right_amplitude) * blend;
            const double frequency = s.present ? s.target_frequency_hz : s.frequency_hz;
            const double slope = s.present ? s.target_frequency_slope_hz_per_second : 0.0;
            const double phase_l = s.left_phase_rad;
            const double phase_r = s.right_phase_rad;
            left += amp_l * std::sin(phase_l);
            right += amp_r * std::sin(phase_r);
            const double instantaneous_hz = std::max(0.0, frequency + slope * t);
            const double phase_step = 2.0 * std::numbers::pi * instantaneous_hz / sample_rate_hz_;
            s.left_phase_rad = std::remainder(s.left_phase_rad + phase_step, 2.0 * std::numbers::pi);
            s.right_phase_rad = std::remainder(s.right_phase_rad + phase_step, 2.0 * std::numbers::pi);
        }
        left *= gain_;
        right *= gain_;
        if (!std::isfinite(left) || !std::isfinite(right)) {
            ++diagnostics_.non_finite_samples;
            left = right = 0.0;
        }
        const double left_delta = left - previous_left;
        const double right_delta = right - previous_right;
        diagnostics_.peak = std::max({diagnostics_.peak, std::abs(left), std::abs(right)});
        diagnostics_.max_sample_jump = std::max({diagnostics_.max_sample_jump,
            std::abs(left_delta), std::abs(right_delta)});
        diagnostics_.max_delta_jump = std::max({diagnostics_.max_delta_jump,
            std::abs(left_delta - previous_left_delta), std::abs(right_delta - previous_right_delta)});
        sum_squares += left * left + right * right;
        output[i] = {static_cast<float>(left), static_cast<float>(right)};
        previous_left = left;
        previous_right = right;
        previous_left_delta = left_delta;
        previous_right_delta = right_delta;
    }
    diagnostics_.rms = std::sqrt(sum_squares / (2.0 * static_cast<double>(frame_count)));
    for (auto it = sources_.begin(); it != sources_.end();) {
        auto& s = it->second;
        s.left_amplitude = s.present ? s.target_left_amplitude : 0.0;
        s.right_amplitude = s.present ? s.target_right_amplitude : 0.0;
        if (s.present) {
            s.frequency_hz = s.target_frequency_hz;
            s.frequency_slope_hz_per_second = s.target_frequency_slope_hz_per_second;
            ++it;
        } else if (s.left_amplitude == 0.0 && s.right_amplitude == 0.0) {
            it = sources_.erase(it);
        } else ++it;
    }
    return output;
}
} // namespace ptm
