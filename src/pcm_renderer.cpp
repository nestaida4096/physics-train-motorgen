#include "ptm/pcm_renderer.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

namespace ptm {
namespace {
std::uint64_t sample_count(const PcmRenderConfig& c) {
    const double count = c.duration_seconds * static_cast<double>(c.sample_rate_hz);
    if (!std::isfinite(count) || count < 1.0 ||
        count > static_cast<double>(std::numeric_limits<std::uint32_t>::max() / 6U))
        throw std::invalid_argument("PCM duration/sample rate produces an unsupported sample count");
    return static_cast<std::uint64_t>(std::llround(count));
}
void validate_config(const PcmRenderConfig& c) {
    if (c.sample_rate_hz < 8000U || c.sample_rate_hz > 384000U)
        throw std::invalid_argument("sample rate must be in [8000, 384000] Hz");
    if (!std::isfinite(c.duration_seconds) || c.duration_seconds <= 0.0)
        throw std::invalid_argument("duration must be finite and positive");
    if (!std::isfinite(c.gain) || c.gain < 0.0)
        throw std::invalid_argument("gain must be finite and nonnegative");
    if (!std::isfinite(c.peak_ceiling) || c.peak_ceiling <= 0.0 || c.peak_ceiling > 1.0)
        throw std::invalid_argument("peak ceiling must be in (0, 1]");
    if (!std::isfinite(c.fade_in_seconds) || c.fade_in_seconds < 0.0 ||
        !std::isfinite(c.fade_out_seconds) || c.fade_out_seconds < 0.0 ||
        c.fade_in_seconds + c.fade_out_seconds > c.duration_seconds)
        throw std::invalid_argument("fade durations must be nonnegative and fit within render duration");
    if (c.bits_per_sample != 16U && c.bits_per_sample != 24U)
        throw std::invalid_argument("only 16-bit and 24-bit PCM are supported");
}
double envelope(std::uint64_t i, std::uint64_t count, const PcmRenderConfig& c) {
    const double t = static_cast<double>(i) / static_cast<double>(c.sample_rate_hz);
    const double total = static_cast<double>(count) / static_cast<double>(c.sample_rate_hz);
    double e = 1.0;
    if (c.fade_in_seconds > 0.0 && t < c.fade_in_seconds)
        e = std::min(e, t / c.fade_in_seconds);
    const double remaining = static_cast<double>(count - 1U - i) / static_cast<double>(c.sample_rate_hz);
    if (c.fade_out_seconds > 0.0 && remaining < c.fade_out_seconds)
        e = std::min(e, remaining / c.fade_out_seconds);
    return std::clamp(e, 0.0, 1.0);
}
double pressure_at(const std::vector<CabinSpectralLine>& lines, std::uint64_t i,
                   std::uint32_t sample_rate, bool left) {
    const double t = static_cast<double>(i) / static_cast<double>(sample_rate);
    double value = 0.0;
    for (const auto& line : lines) {
        const double amplitude = left ? line.left_pressure_amplitude_pa : line.right_pressure_amplitude_pa;
        const double phase = left ? line.left_phase_rad : line.right_phase_rad;
        const double integrated_cycles = line.frequency_hz * t +
            0.5 * line.frequency_slope_hz_per_second * t * t;
        value += amplitude * std::sin(2.0 * std::numbers::pi * integrated_cycles + phase);
    }
    return value;
}
void put_u16(std::ofstream& out, std::uint16_t value) {
    out.put(static_cast<char>(value & 0xffU));
    out.put(static_cast<char>((value >> 8U) & 0xffU));
}
void put_u32(std::ofstream& out, std::uint32_t value) {
    for (unsigned shift = 0; shift < 32U; shift += 8U)
        out.put(static_cast<char>((value >> shift) & 0xffU));
}
}

PcmAudio render_stereo_pcm(const std::vector<CabinSpectralLine>& lines,
                           const PcmRenderConfig& config) {
    validate_config(config);
    if (lines.empty()) throw std::invalid_argument("cannot render an empty acoustic spectrum");
    for (const auto& line : lines) {
        if (!std::isfinite(line.frequency_hz) || line.frequency_hz <= 0.0 ||
            !std::isfinite(line.left_pressure_amplitude_pa) || line.left_pressure_amplitude_pa < 0.0 ||
            !std::isfinite(line.right_pressure_amplitude_pa) || line.right_pressure_amplitude_pa < 0.0 ||
            !std::isfinite(line.left_phase_rad) || !std::isfinite(line.right_phase_rad) ||
            !std::isfinite(line.frequency_slope_hz_per_second))
            throw std::invalid_argument("spectrum contains invalid frequency, pressure or phase");
    }
    const auto count = sample_count(config);
    const auto total_samples = count * 2U;
    if (total_samples > static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max()))
        throw std::invalid_argument("PCM buffer is too large for this platform");
    PcmAudio audio;
    audio.sample_rate_hz = config.sample_rate_hz;
    audio.bits_per_sample = config.bits_per_sample;
    audio.interleaved_samples.resize(static_cast<std::size_t>(total_samples));

    double peak = 0.0;
    for (std::uint64_t i = 0; i < count; ++i) {
        const double fade = envelope(i, count, config);
        const double left = pressure_at(lines, i, config.sample_rate_hz, true) * fade;
        const double right = pressure_at(lines, i, config.sample_rate_hz, false) * fade;
        if (!std::isfinite(left) || !std::isfinite(right))
            throw std::invalid_argument("spectrum sum is non-finite at the selected sample rate");
        peak = std::max({peak, std::abs(left), std::abs(right)});
    }
    audio.peak_before_gain = peak;
    double applied_gain = config.gain;
    if (config.prevent_clipping && peak > 0.0)
        applied_gain = std::min(applied_gain, config.peak_ceiling / peak);
    audio.applied_gain = applied_gain;
    const std::int32_t positive_max = config.bits_per_sample == 24U ? 8388607 : 32767;
    const std::int32_t negative_min = config.bits_per_sample == 24U ? -8388608 : -32768;
    const double scale = static_cast<double>(positive_max);
    double output_peak = 0.0;
    for (std::uint64_t i = 0; i < count; ++i) {
        const double fade = envelope(i, count, config);
        const double left = pressure_at(lines, i, config.sample_rate_hz, true) * fade * applied_gain;
        const double right = pressure_at(lines, i, config.sample_rate_hz, false) * fade * applied_gain;
        output_peak = std::max({output_peak, std::abs(left), std::abs(right)});
        const double channel_samples[] = {left, right};
        for (std::size_t channel = 0; channel < 2U; ++channel) {
            const double sample = channel_samples[channel];
            const double bounded = std::clamp(sample, -1.0, 1.0);
            if (bounded != sample) ++audio.clipped_samples;
            const auto quantized = static_cast<std::int32_t>(std::llround(bounded * scale));
            audio.interleaved_samples[static_cast<std::size_t>(i * 2U + channel)] =
                std::clamp(quantized, negative_min, positive_max);
        }
    }
    audio.peak_after_gain = output_peak;
    return audio;
}

void write_pcm_wav(const std::filesystem::path& path, const PcmAudio& audio) {
    if (audio.channels != 2U || (audio.bits_per_sample != 16U && audio.bits_per_sample != 24U) ||
        audio.sample_rate_hz < 8000U || audio.sample_rate_hz > 384000U ||
        audio.interleaved_samples.empty() || audio.interleaved_samples.size() % 2U != 0U)
        throw std::invalid_argument("invalid PCM audio metadata or sample buffer");
    const std::int32_t min_sample = audio.bits_per_sample == 24U ? -8388608 : -32768;
    const std::int32_t max_sample = audio.bits_per_sample == 24U ? 8388607 : 32767;
    for (const auto sample : audio.interleaved_samples) {
        if (sample < min_sample || sample > max_sample)
            throw std::invalid_argument("PCM sample is outside the selected bit-depth range");
    }
    const std::uint32_t bytes_per_sample = audio.bits_per_sample / 8U;
    const std::uint64_t data_size_64 = static_cast<std::uint64_t>(audio.interleaved_samples.size()) * bytes_per_sample;
    if (data_size_64 > std::numeric_limits<std::uint32_t>::max() - 36U)
        throw std::invalid_argument("WAV exceeds RIFF 32-bit size limit");
    const auto data_size = static_cast<std::uint32_t>(data_size_64);
    const std::uint16_t block_align = static_cast<std::uint16_t>(audio.channels * bytes_per_sample);
    const std::uint32_t byte_rate = audio.sample_rate_hz * block_align;
    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("cannot open WAV output: " + path.string());
    out.write("RIFF", 4); put_u32(out, 36U + data_size); out.write("WAVE", 4);
    out.write("fmt ", 4); put_u32(out, 16U); put_u16(out, 1U); put_u16(out, audio.channels);
    put_u32(out, audio.sample_rate_hz); put_u32(out, byte_rate); put_u16(out, block_align);
    put_u16(out, audio.bits_per_sample); out.write("data", 4); put_u32(out, data_size);
    for (const auto sample : audio.interleaved_samples) {
        const auto value = static_cast<std::uint32_t>(sample);
        for (std::uint32_t byte = 0; byte < bytes_per_sample; ++byte)
            out.put(static_cast<char>((value >> (byte * 8U)) & 0xffU));
    }
    if (!out) throw std::runtime_error("failed while writing WAV output: " + path.string());
}
}
