#pragma once
#include <cstddef>
#include <cstdint>
#include <atomic>
#include <memory>
#include <vector>

namespace ptm {

struct StereoFrame {
    float left{0.0F};
    float right{0.0F};
};

// Producer-side linear transition helper; never called from the device callback.
void crossfade_stereo_frames(const StereoFrame* previous, const StereoFrame* next,
                             StereoFrame* output, std::size_t count) noexcept;

class AudioBlockCrossfader {
public:
    explicit AudioBlockCrossfader(std::size_t crossfade_frames);
    // Producer-thread only. The block must contain at least crossfade_frames samples.
    void process(StereoFrame* block, std::size_t frame_count);
private:
    std::vector<StereoFrame> previous_tail_;
    bool has_previous_{false};
};

class SpscAudioRingBuffer {
public:
    explicit SpscAudioRingBuffer(std::size_t capacity_frames);
    SpscAudioRingBuffer(const SpscAudioRingBuffer&) = delete;
    SpscAudioRingBuffer& operator=(const SpscAudioRingBuffer&) = delete;

    // Exactly one producer may call write(); exactly one consumer may call consume().
    [[nodiscard]] std::size_t write(const StereoFrame* frames, std::size_t count) noexcept;
    // Always writes count frames; missing frames are zero-filled.
    [[nodiscard]] std::size_t consume(StereoFrame* output, std::size_t count) noexcept;
    [[nodiscard]] std::size_t available_frames() const noexcept;
    [[nodiscard]] std::size_t capacity_frames() const noexcept;
    [[nodiscard]] std::uint64_t underrun_frames() const noexcept;
    [[nodiscard]] std::uint64_t overrun_frames() const noexcept;

private:
    const std::size_t capacity_;
    const std::size_t mask_;
    std::unique_ptr<StereoFrame[]> storage_;
    alignas(64) std::atomic<std::uint64_t> write_index_{0};
    alignas(64) std::atomic<std::uint64_t> read_index_{0};
    alignas(64) std::atomic<std::uint64_t> underrun_frames_{0};
    alignas(64) std::atomic<std::uint64_t> overrun_frames_{0};
};

class RealtimeAudioDevice {
public:
    explicit RealtimeAudioDevice(SpscAudioRingBuffer& ring, std::uint32_t sample_rate_hz = 48000);
    ~RealtimeAudioDevice();
    RealtimeAudioDevice(const RealtimeAudioDevice&) = delete;
    RealtimeAudioDevice& operator=(const RealtimeAudioDevice&) = delete;

    void start();
    void stop() noexcept;
    [[nodiscard]] bool is_running() const noexcept;
    [[nodiscard]] std::uint64_t callback_count() const noexcept;
    [[nodiscard]] std::uint64_t max_callback_time_ns() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace ptm
