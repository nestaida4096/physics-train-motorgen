#include "ptm/streaming_pcm_renderer.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

int main() {
    try {
        ptm::StreamingPcmRenderer renderer(48000, 0.1);
        ptm::CabinSpectralLine line;
        line.frequency_hz = 525.0;
        line.source_label = "carrier";
        line.left_pressure_amplitude_pa = 0.5;
        line.right_pressure_amplitude_pa = 0.5;
        auto a = renderer.render({line}, 480);
        auto b = renderer.render({line}, 480);
        if (a.size() != 480 || b.size() != 480) throw std::runtime_error("block size");
        const double boundary_jump = std::abs(static_cast<double>(b.front()[0]) - a.back()[0]);
        if (boundary_jump > 0.02) throw std::runtime_error("block-boundary phase discontinuity");
        const auto d = renderer.diagnostics();
        if (d.non_finite_samples != 0 || d.rms <= 0.0 || d.peak <= 0.0)
            throw std::runtime_error("invalid streaming diagnostics");
        auto silent = renderer.render({}, 480);
        if (silent.size() != 480 || renderer.diagnostics().non_finite_samples != 0)
            throw std::runtime_error("source removal block");
        std::cout << "streaming PCM tests passed; boundary_jump=" << boundary_jump
                  << " peak=" << d.peak << " rms=" << d.rms
                  << " max_jump=" << d.max_sample_jump
                  << " max_delta_jump=" << d.max_delta_jump << "\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "STREAMING PCM TEST FAILURE: " << e.what() << "\n";
        return 1;
    }
}
