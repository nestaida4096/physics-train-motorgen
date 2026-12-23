#include "ptm/pcm_renderer.hpp"
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>

static void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}
static std::uint32_t read_u32(const std::string& bytes, std::size_t offset) {
    return static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[offset])) |
        (static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[offset+1])) << 8U) |
        (static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[offset+2])) << 16U) |
        (static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[offset+3])) << 24U);
}
int main() {
    try {
        ptm::CabinSpectralLine line;
        line.frequency_hz = 440.0;
        line.left_pressure_amplitude_pa = 0.2;
        line.right_pressure_amplitude_pa = 0.1;
        line.left_phase_rad = 0.0;
        line.right_phase_rad = 0.4;
        ptm::PcmRenderConfig config;
        config.sample_rate_hz = 8000;
        config.duration_seconds = 0.05;
        config.fade_in_seconds = 0.0;
        config.fade_out_seconds = 0.0;
        config.gain = 0.8;
        config.peak_ceiling = 0.9;
        const auto first = ptm::render_stereo_pcm({line}, config);
        const auto second = ptm::render_stereo_pcm({line}, config);
        auto chirped_line = line;
        chirped_line.frequency_slope_hz_per_second = 1800.0;
        const auto chirped = ptm::render_stereo_pcm({chirped_line}, config);
        require(chirped.interleaved_samples != first.interleaved_samples,
                "linear frequency ramp changes the rendered waveform");
        require(first.interleaved_samples == second.interleaved_samples,
                "PCM rendering is deterministic");
        require(first.channels == 2 && first.bits_per_sample == 24 &&
                first.sample_rate_hz == 8000, "PCM metadata");
        require(first.interleaved_samples.size() == 800, "PCM frame count");
        require(first.interleaved_samples[1] != first.interleaved_samples[0],
                "left and right channels are independently rendered");
        require(first.clipped_samples == 0 && first.peak_after_gain <= config.peak_ceiling + 1e-9,
                "peak protection prevents clipping");

        const auto wav_path = std::filesystem::temp_directory_path() / "ptm-phase3-test.wav";
        ptm::write_pcm_wav(wav_path, first);
        std::ifstream wav_file(wav_path, std::ios::binary);
        const std::string wav((std::istreambuf_iterator<char>(wav_file)),
                              std::istreambuf_iterator<char>());
        require(wav.size() == 44U + first.interleaved_samples.size() * 3U,
                "24-bit WAV data size");
        require(wav.substr(0,4) == "RIFF" && wav.substr(8,4) == "WAVE" &&
                wav.substr(12,4) == "fmt " && wav.substr(36,4) == "data",
                "RIFF/WAVE chunk identifiers");
        require(read_u32(wav, 24) == 8000U && read_u32(wav, 40) == 2400U,
                "WAV sample rate and data chunk size");
        require(static_cast<unsigned char>(wav[34]) == 24U,
                "WAV is 24-bit PCM");
        wav_file.close();
        std::filesystem::remove(wav_path);

        auto sixteen = config;
        sixteen.bits_per_sample = 16;
        const auto pcm16 = ptm::render_stereo_pcm({line}, sixteen);
        const auto wav16_path = std::filesystem::temp_directory_path() / "ptm-phase3-test-16.wav";
        ptm::write_pcm_wav(wav16_path, pcm16);
        std::ifstream wav16_file(wav16_path, std::ios::binary);
        const std::string wav16((std::istreambuf_iterator<char>(wav16_file)),
                                std::istreambuf_iterator<char>());
        require(static_cast<unsigned char>(wav16[34]) == 16U &&
                wav16.size() == 44U + pcm16.interleaved_samples.size() * 2U,
                "16-bit WAV encoding");
        wav16_file.close();
        std::filesystem::remove(wav16_path);

        auto unprotected = config;
        unprotected.prevent_clipping = false;
        unprotected.gain = 20.0;
        const auto over = ptm::render_stereo_pcm({line}, unprotected);
        require(over.clipped_samples > 0, "unprotected over-range samples are counted");

        auto malformed = first;
        malformed.interleaved_samples[0] = 9000000;
        bool range_rejected = false;
        try { ptm::write_pcm_wav(std::filesystem::temp_directory_path() / "ptm-invalid.wav", malformed); }
        catch (const std::invalid_argument&) { range_rejected = true; }
        require(range_rejected, "out-of-range PCM samples rejected before WAV write");

        auto faded = config;
        faded.fade_in_seconds = 0.01;
        faded.fade_out_seconds = 0.01;
        const auto fade_pcm = ptm::render_stereo_pcm({line}, faded);
        require(fade_pcm.interleaved_samples.front() == 0 &&
                fade_pcm.interleaved_samples[fade_pcm.interleaved_samples.size()-2U] == 0,
                "fade-in and fade-out reach zero at file boundaries");

        auto invalid = config;
        invalid.sample_rate_hz = 1000;
        bool rejected = false;
        try { (void)ptm::render_stereo_pcm({line}, invalid); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "unsupported sample rate rejected");
        rejected = false;
        try { (void)ptm::render_stereo_pcm({}, config); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "empty spectrum rejected");
        invalid = config;
        invalid.bits_per_sample = 32;
        rejected = false;
        try { (void)ptm::render_stereo_pcm({line}, invalid); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "unsupported bit depth rejected");
        auto invalid_slope = line;
        invalid_slope.frequency_slope_hz_per_second = std::numeric_limits<double>::quiet_NaN();
        rejected = false;
        try { (void)ptm::render_stereo_pcm({invalid_slope}, config); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "non-finite frequency slope rejected");

        std::cout << "Phase 3 offline PCM/WAV tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Phase 3 PCM/WAV test failure: " << error.what() << '\n';
        return 1;
    }
}
