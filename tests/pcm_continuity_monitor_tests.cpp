#include "ptm/realtime_audio.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

int main() {
    try {
        ptm::PcmContinuityMonitor monitor;
        ptm::StereoFrame first[] = {{0.0F, 0.0F}, {0.1F, -0.1F}};
        ptm::StereoFrame second[] = {{0.2F, -0.2F}, {0.2F, -0.2F}};
        monitor.process(first, 2);
        monitor.process(second, 2);
        if (monitor.max_sample_jump() < 0.099 || monitor.max_delta_jump() < 0.099)
            throw std::runtime_error("callback continuity metrics missed boundary jumps");
        ptm::StereoFrame invalid[] = {{std::numeric_limits<float>::quiet_NaN(), 0.0F}};
        monitor.process(invalid, 1);
        if (monitor.non_finite_samples() != 1 || invalid[0].left != 0.0F)
            throw std::runtime_error("non-finite callback samples were not sanitized");
        std::cout << "PCM continuity monitor tests passed; max_jump=" << monitor.max_sample_jump()
                  << " max_delta_jump=" << monitor.max_delta_jump()
                  << " non_finite=" << monitor.non_finite_samples() << "\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "PCM CONTINUITY MONITOR TEST FAILURE: " << e.what() << "\n";
        return 1;
    }
}
