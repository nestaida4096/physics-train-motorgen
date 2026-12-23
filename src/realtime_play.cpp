#include "ptm/acoustic_model.hpp"
#include "ptm/electrical_model.hpp"
#include "ptm/pcm_renderer.hpp"
#include "ptm/profile.hpp"
#include "ptm/realtime_audio.hpp"
#include <algorithm>
#include <chrono>
#include <exception>
#include <iostream>
#include <string>
#include <limits>
#include <thread>
#include <vector>

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--help") {
        std::cout << "usage: ptm_realtime_play <profile.json> [duration_seconds] [sample_rate_hz]\n";
        return 0;
    }
    if (argc < 2 || argc > 4) {
        std::cerr << "usage: ptm_realtime_play <profile.json> [duration_seconds] [sample_rate_hz]\n";
        return 2;
    }
    try {
        ptm::PcmRenderConfig config;
        if (argc >= 3) config.duration_seconds = std::stod(argv[2]);
        if (argc >= 4) {
            const auto rate = std::stoul(argv[3]);
            if (rate > std::numeric_limits<std::uint32_t>::max())
                throw std::invalid_argument("sample rate is outside the supported integer range");
            config.sample_rate_hz = static_cast<std::uint32_t>(rate);
        }
        const auto profile = ptm::load_profile(argv[1]);
        const ptm::ElectricalModel electrical_model(profile);
        const auto electrical = electrical_model.evaluate(
            {20.0, 0.0, 0.7, ptm::OperatingMode::Motoring}, 0.01);
        const ptm::AcousticModel acoustic_model;
        const auto lines = acoustic_model.evaluate(electrical, profile.motor, profile.inverter);
        const auto pcm = ptm::render_stereo_pcm(lines, config);
        const std::size_t total_frames = pcm.interleaved_samples.size() / 2U;
        ptm::SpscAudioRingBuffer ring(16384U);
        ptm::RealtimeAudioDevice device(ring, pcm.sample_rate_hz);
        std::vector<ptm::StereoFrame> staging(1024U);
        auto convert = [&](std::size_t frame) {
            const double max_value = pcm.bits_per_sample == 24U ? 8388607.0 : 32767.0;
            return ptm::StereoFrame{
                static_cast<float>(static_cast<double>(pcm.interleaved_samples[frame*2U]) / max_value),
                static_cast<float>(static_cast<double>(pcm.interleaved_samples[frame*2U+1U]) / max_value)};
        };

        std::size_t cursor = 0;
        const std::size_t prefill = std::min(total_frames, ring.capacity_frames());
        while (cursor < prefill) {
            const auto count = std::min(staging.size(), prefill - cursor);
            for (std::size_t i = 0; i < count; ++i) staging[i] = convert(cursor + i);
            cursor += ring.write(staging.data(), count);
        }
        device.start();
        while (cursor < total_frames) {
            const auto free = ring.capacity_frames() - ring.available_frames();
            if (free == 0U) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            const auto count = std::min({staging.size(), free, total_frames - cursor});
            for (std::size_t i = 0; i < count; ++i) staging[i] = convert(cursor + i);
            cursor += ring.write(staging.data(), count);
        }
        // All PCM frames have been published. Subsequent zero-fill is normal stream
        // completion, not a producer underrun.
        ring.mark_finished();
        const auto drain_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (ring.available_frames() != 0U && std::chrono::steady_clock::now() < drain_deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        const bool drained = ring.available_frames() == 0U;
        device.stop();
        std::cout << "frames=" << total_frames << " sample_rate_hz=" << pcm.sample_rate_hz
                  << " underrun_frames=" << ring.underrun_frames()
                  << " overrun_frames=" << ring.overrun_frames()
                  << " callbacks=" << device.callback_count()
                  << " callback_max_ns=" << device.max_callback_time_ns()
                  << " drained=" << (drained ? "true" : "false") << '\n';
        return drained && ring.overrun_frames() == 0U && ring.underrun_frames() == 0U ? 0 : 3;
    } catch (const std::exception& error) {
        std::cerr << "realtime playback error: " << error.what() << '\n';
        return 1;
    }
}
