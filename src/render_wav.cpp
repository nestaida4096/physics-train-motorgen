#include "ptm/acoustic_model.hpp"
#include "ptm/electrical_model.hpp"
#include "ptm/pcm_renderer.hpp"
#include "ptm/profile.hpp"
#include <exception>
#include <iostream>
#include <limits>
#include <string>

int main(int argc, char** argv) {
    if (argc < 2 || argc > 5) {
        std::cerr << "usage: ptm_render_wav <profile.json> [output.wav] [duration_seconds] [sample_rate_hz]\n";
        return 2;
    }
    try {
        const auto profile = ptm::load_profile(argv[1]);
        ptm::PcmRenderConfig config;
        const std::string output = argc >= 3 ? argv[2] : "train-motor.wav";
        if (argc >= 4) config.duration_seconds = std::stod(argv[3]);
        if (argc >= 5) {
            const auto parsed_rate = std::stoul(argv[4]);
            if (parsed_rate > std::numeric_limits<std::uint32_t>::max())
                throw std::invalid_argument("sample rate is outside the supported integer range");
            config.sample_rate_hz = static_cast<std::uint32_t>(parsed_rate);
        }
        const ptm::ElectricalModel electrical_model(profile);
        const auto electrical = electrical_model.evaluate(
            {20.0, 0.0, 0.7, ptm::OperatingMode::Motoring}, 0.01);
        const ptm::AcousticModel acoustic_model;
        const auto lines = acoustic_model.evaluate(electrical, profile.motor, profile.inverter);
        const auto pcm = ptm::render_stereo_pcm(lines, config);
        ptm::write_pcm_wav(output, pcm);
        std::cout << "output=" << output << " sample_rate_hz=" << pcm.sample_rate_hz
                  << " channels=" << pcm.channels << " bits_per_sample=" << pcm.bits_per_sample
                  << " frames=" << pcm.interleaved_samples.size() / pcm.channels
                  << " peak=" << pcm.peak_after_gain << " applied_gain=" << pcm.applied_gain
                  << " clipped_samples=" << pcm.clipped_samples << '\n';
        return pcm.clipped_samples == 0U ? 0 : 3;
    } catch (const std::exception& error) {
        std::cerr << "WAV render error: " << error.what() << '\n';
        return 1;
    }
}
