#include "ptm/realtime_audio.hpp"
#include <atomic>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

static void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}
int main() {
    try {
        bool rejected = false;
        try { ptm::SpscAudioRingBuffer invalid(100U); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "non-power-of-two ring capacity rejected");

        const ptm::StereoFrame old_block[] = {{0.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 0.0F}};
        const ptm::StereoFrame new_block[] = {{1.0F, -1.0F}, {1.0F, -1.0F}, {1.0F, -1.0F}};
        ptm::StereoFrame blended[3]{};
        ptm::crossfade_stereo_frames(old_block, new_block, blended, 3U);
        require(blended[0].left == 0.0F && blended[1].left == 0.5F && blended[2].left == 1.0F,
                "producer crossfade transitions linearly without a first-frame jump");

        ptm::AudioBlockCrossfader block_fader(4U);
        ptm::StereoFrame transition_old[8]{};
        ptm::StereoFrame transition_new[8];
        for (auto& frame : transition_new) frame = {1.0F, -1.0F};
        block_fader.process(transition_old, 8U);
        block_fader.process(transition_new, 8U);
        require(transition_new[0].left == 0.0F && transition_new[1].left > 0.0F &&
                transition_new[3].left == 1.0F && transition_new[4].left == 1.0F,
                "block crossfader smooths producer-side parameter transition");

        ptm::SpscAudioRingBuffer ring(8U);
        const ptm::StereoFrame input[] = {
            {1.0F, -1.0F}, {2.0F, -2.0F}, {3.0F, -3.0F},
            {4.0F, -4.0F}, {5.0F, -5.0F}, {6.0F, -6.0F},
            {7.0F, -7.0F}, {8.0F, -8.0F}, {9.0F, -9.0F}
        };
        require(ring.write(input, 9U) == 8U, "ring accepts only available capacity");
        require(ring.overrun_frames() == 1U, "ring reports dropped producer frame");
        ptm::StereoFrame output[10]{};
        require(ring.consume(output, 10U) == 8U, "ring returns available frames");
        require(output[0].left == 1.0F && output[7].right == -8.0F,
                "ring preserves stereo frame ordering");
        require(output[8].left == 0.0F && output[9].right == 0.0F,
                "consumer underrun is zero-filled");
        require(ring.underrun_frames() == 2U, "ring reports underrun frame count");

        const ptm::StereoFrame wrap_in[] = {{10.0F, -10.0F}, {11.0F, -11.0F}, {12.0F, -12.0F}};
        require(ring.write(wrap_in, 3U) == 3U, "ring writes after wraparound");
        ptm::StereoFrame wrap_out[3]{};
        require(ring.consume(wrap_out, 3U) == 3U && wrap_out[2].left == 12.0F,
                "ring reads after wraparound");

        constexpr std::size_t total = 200000U;
        ptm::SpscAudioRingBuffer concurrent(1024U);
        std::atomic<bool> producer_done{false};
        std::atomic<bool> sequence_ok{true};
        std::thread producer([&] {
            for (std::size_t i = 0; i < total;) {
                const ptm::StereoFrame frame{static_cast<float>(i), -static_cast<float>(i)};
                const auto written = concurrent.write(&frame, 1U);
                i += written;
                if (written == 0U) std::this_thread::yield();
            }
            producer_done.store(true, std::memory_order_release);
        });
        std::thread consumer([&] {
            std::size_t expected = 0;
            while (expected < total) {
                if (concurrent.available_frames() == 0U) {
                    if (producer_done.load(std::memory_order_acquire) && expected == total) break;
                    std::this_thread::yield();
                    continue;
                }
                ptm::StereoFrame frame{};
                if (concurrent.consume(&frame, 1U) == 1U) {
                    if (frame.left != static_cast<float>(expected) ||
                        frame.right != -static_cast<float>(expected))
                        sequence_ok.store(false, std::memory_order_relaxed);
                    ++expected;
                }
            }
        });
        producer.join();
        consumer.join();
        require(sequence_ok.load(), "SPSC concurrent transfer preserves frame order");
        require(concurrent.available_frames() == 0U, "SPSC ring drains completely");

        std::cout << "Phase 3 realtime ring tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Phase 3 realtime test failure: " << error.what() << '\n';
        return 1;
    }
}
