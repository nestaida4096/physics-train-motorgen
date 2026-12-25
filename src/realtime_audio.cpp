#include "ptm/realtime_audio.hpp"
#include "miniaudio.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>

namespace ptm {
static_assert(sizeof(StereoFrame) == sizeof(float) * 2U, "StereoFrame must be two packed float samples");
static_assert(std::atomic<std::uint64_t>::is_always_lock_free, "Realtime ring requires lock-free 64-bit atomics");

void crossfade_stereo_frames(const StereoFrame* previous, const StereoFrame* next,
                             StereoFrame* output, std::size_t count) noexcept {
    if (previous == nullptr || next == nullptr || output == nullptr || count == 0U) return;
    for (std::size_t i = 0; i < count; ++i) {
        const float alpha = count == 1U ? 1.0F :
            static_cast<float>(i) / static_cast<float>(count - 1U);
        const float inverse = 1.0F - alpha;
        output[i].left = previous[i].left * inverse + next[i].left * alpha;
        output[i].right = previous[i].right * inverse + next[i].right * alpha;
    }
}


void PcmContinuityMonitor::process(StereoFrame* frames, std::size_t count) noexcept {
    if (frames == nullptr) return;
    const auto update_max = [](std::atomic<std::uint64_t>& target, double value) {
        const auto scaled = static_cast<std::uint64_t>(std::max(0.0, std::min(value, 1.0e6)) * 1.0e9);
        auto previous = target.load(std::memory_order_relaxed);
        while (scaled > previous && !target.compare_exchange_weak(
            previous, scaled, std::memory_order_relaxed, std::memory_order_relaxed)) {}
    };
    for (std::size_t i = 0; i < count; ++i) {
        if (!std::isfinite(frames[i].left) || !std::isfinite(frames[i].right)) {
            non_finite_samples_.fetch_add(1U, std::memory_order_relaxed);
            frames[i] = {};
        }
        const double left_delta = static_cast<double>(frames[i].left) - previous_.left;
        const double right_delta = static_cast<double>(frames[i].right) - previous_.right;
        if (has_previous_) {
            update_max(max_sample_jump_scaled_, std::max(std::abs(left_delta), std::abs(right_delta)));
            update_max(max_delta_jump_scaled_, std::max(
                std::abs(left_delta - previous_left_delta_),
                std::abs(right_delta - previous_right_delta_)));
        }
        previous_ = frames[i];
        previous_left_delta_ = left_delta;
        previous_right_delta_ = right_delta;
        has_previous_ = true;
    }
}

double PcmContinuityMonitor::max_sample_jump() const noexcept {
    return static_cast<double>(max_sample_jump_scaled_.load(std::memory_order_relaxed)) / 1.0e9;
}
double PcmContinuityMonitor::max_delta_jump() const noexcept {
    return static_cast<double>(max_delta_jump_scaled_.load(std::memory_order_relaxed)) / 1.0e9;
}
std::uint64_t PcmContinuityMonitor::non_finite_samples() const noexcept {
    return non_finite_samples_.load(std::memory_order_relaxed);
}

SpscAudioRingBuffer::SpscAudioRingBuffer(std::size_t capacity_frames)
    : capacity_(capacity_frames), mask_(capacity_frames - 1U),
      storage_(std::make_unique<StereoFrame[]>(capacity_frames)) {
    if (capacity_frames < 2U || (capacity_frames & (capacity_frames - 1U)) != 0U)
        throw std::invalid_argument("audio ring capacity must be a power of two and at least two frames");
}

std::size_t SpscAudioRingBuffer::write(const StereoFrame* frames, std::size_t count) noexcept {
    if (frames == nullptr || count == 0U) return 0U;
    const auto write = write_index_.load(std::memory_order_relaxed);
    const auto read = read_index_.load(std::memory_order_acquire);
    const auto used = static_cast<std::size_t>(write - read);
    const auto free = capacity_ - std::min(used, capacity_);
    const auto accepted = std::min(count, free);
    for (std::size_t i = 0; i < accepted; ++i)
        storage_[static_cast<std::size_t>((write + i) & mask_)] = frames[i];
    write_index_.store(write + accepted, std::memory_order_release);
    if (accepted < count)
        overrun_frames_.fetch_add(static_cast<std::uint64_t>(count - accepted), std::memory_order_relaxed);
    return accepted;
}

std::size_t SpscAudioRingBuffer::consume(StereoFrame* output, std::size_t count) noexcept {
    if (output == nullptr || count == 0U) return 0U;
    const auto read = read_index_.load(std::memory_order_relaxed);
    const auto write = write_index_.load(std::memory_order_acquire);
    const auto available = static_cast<std::size_t>(write - read);
    const auto consumed = std::min(count, available);
    for (std::size_t i = 0; i < consumed; ++i)
        output[i] = storage_[static_cast<std::size_t>((read + i) & mask_)];
    for (std::size_t i = consumed; i < count; ++i)
        output[i] = StereoFrame{};
    read_index_.store(read + consumed, std::memory_order_release);
    if (consumed < count && !producer_finished_.load(std::memory_order_acquire))
        underrun_frames_.fetch_add(static_cast<std::uint64_t>(count - consumed), std::memory_order_relaxed);
    return consumed;
}

std::size_t SpscAudioRingBuffer::available_frames() const noexcept {
    const auto write = write_index_.load(std::memory_order_acquire);
    const auto read = read_index_.load(std::memory_order_acquire);
    return std::min(static_cast<std::size_t>(write - read), capacity_);
}
std::size_t SpscAudioRingBuffer::capacity_frames() const noexcept { return capacity_; }
void SpscAudioRingBuffer::mark_finished() noexcept {
    producer_finished_.store(true, std::memory_order_release);
}
std::uint64_t SpscAudioRingBuffer::underrun_frames() const noexcept {
    return underrun_frames_.load(std::memory_order_relaxed);
}
std::uint64_t SpscAudioRingBuffer::overrun_frames() const noexcept {
    return overrun_frames_.load(std::memory_order_relaxed);
}

struct RealtimeAudioDevice::Impl {
    explicit Impl(SpscAudioRingBuffer& source, std::uint32_t rate) : ring(source), sample_rate(rate) {
        if (rate < 8000U || rate > 384000U)
            throw std::invalid_argument("real-time sample rate must be in [8000, 384000] Hz");
    }
    static void callback(ma_device* device, void* output, const void*, ma_uint32 frame_count) {
        auto* self = static_cast<Impl*>(device->pUserData);
        const auto begin = std::chrono::steady_clock::now();
        auto* frames = static_cast<StereoFrame*>(output);
        (void)self->ring.consume(frames, frame_count);
        self->continuity.process(frames, frame_count);
        const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - begin).count();
        const auto duration = elapsed > 0 ? static_cast<std::uint64_t>(elapsed) : 0U;
        self->callback_count.fetch_add(1U, std::memory_order_relaxed);
        auto previous = self->max_callback_time_ns.load(std::memory_order_relaxed);
        while (duration > previous &&
               !self->max_callback_time_ns.compare_exchange_weak(
                   previous, duration, std::memory_order_relaxed, std::memory_order_relaxed)) {}
    }
    SpscAudioRingBuffer& ring;
    std::uint32_t sample_rate;
    ma_device device{};
    std::atomic<std::uint64_t> callback_count{0};
    std::atomic<std::uint64_t> max_callback_time_ns{0};
    PcmContinuityMonitor continuity;
    bool initialized{false};
    bool started{false};
};

RealtimeAudioDevice::RealtimeAudioDevice(SpscAudioRingBuffer& ring, std::uint32_t sample_rate_hz)
    : impl_(std::make_unique<Impl>(ring, sample_rate_hz)) {}
RealtimeAudioDevice::~RealtimeAudioDevice() { stop(); }
void RealtimeAudioDevice::start() {
    if (impl_->started) return;
    auto config = ma_device_config_init(ma_device_type_playback);
    config.playback.format = ma_format_f32;
    config.playback.channels = 2;
    config.sampleRate = impl_->sample_rate;
    config.periodSizeInFrames = 256;
    config.dataCallback = &Impl::callback;
    config.pUserData = impl_.get();
    const auto init_result = ma_device_init(nullptr, &config, &impl_->device);
    if (init_result != MA_SUCCESS)
        throw std::runtime_error("miniaudio device initialization failed: " + std::to_string(init_result));
    impl_->initialized = true;
    const auto start_result = ma_device_start(&impl_->device);
    if (start_result != MA_SUCCESS) {
        ma_device_uninit(&impl_->device);
        impl_->initialized = false;
        throw std::runtime_error("miniaudio device start failed: " + std::to_string(start_result));
    }
    impl_->started = true;
}
void RealtimeAudioDevice::stop() noexcept {
    if (!impl_) return;
    if (impl_->initialized) {
        if (impl_->started) (void)ma_device_stop(&impl_->device);
        ma_device_uninit(&impl_->device);
        impl_->initialized = false;
        impl_->started = false;
    }
}
bool RealtimeAudioDevice::is_running() const noexcept { return impl_ && impl_->started; }
std::uint64_t RealtimeAudioDevice::callback_count() const noexcept {
    return impl_ ? impl_->callback_count.load(std::memory_order_relaxed) : 0U;
}
std::uint64_t RealtimeAudioDevice::max_callback_time_ns() const noexcept {
    return impl_ ? impl_->max_callback_time_ns.load(std::memory_order_relaxed) : 0U;
}
double RealtimeAudioDevice::callback_output_max_sample_jump() const noexcept {
    return impl_ ? impl_->continuity.max_sample_jump() : 0.0;
}
double RealtimeAudioDevice::callback_output_max_delta_jump() const noexcept {
    return impl_ ? impl_->continuity.max_delta_jump() : 0.0;
}
std::uint64_t RealtimeAudioDevice::callback_output_non_finite_samples() const noexcept {
    return impl_ ? impl_->continuity.non_finite_samples() : 0U;
}

} // namespace ptm
