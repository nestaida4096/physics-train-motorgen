#include "ptm/acoustic_model.hpp"
#include "ptm/electrical_model.hpp"
#include "ptm/live_control.hpp"
#include "ptm/pwm_schedule.hpp"
#include "ptm/pcm_renderer.hpp"
#include "ptm/profile.hpp"
#include "ptm/realtime_audio.hpp"
#include "ptm/vehicle_dynamics.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iostream>
#include <numbers>
#include <utility>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {
constexpr std::uint32_t sample_rate = 48000U;
constexpr std::size_t block_frames = 480U;
constexpr std::size_t transition_frames = 128U;
constexpr double block_seconds = static_cast<double>(block_frames) / sample_rate;

ptm::OperatingMode operating_mode(const ptm::MasterControllerCommand& command) {
    if (command.action == ptm::MasterControllerAction::Power) return ptm::OperatingMode::Motoring;
    if (command.action == ptm::MasterControllerAction::ServiceBrake ||
        command.action == ptm::MasterControllerAction::EmergencyBrake)
        return ptm::OperatingMode::ElectricBraking;
    return ptm::OperatingMode::Coast;
}

void inherit_phases(std::vector<ptm::CabinSpectralLine>& next,
                    const std::vector<ptm::CabinSpectralLine>& previous) {
    std::vector<bool> used(previous.size(), false);
    for (auto& line : next) for (std::size_t i = 0; i < previous.size(); ++i) {
        if (!used[i] && line.source_kind == previous[i].source_kind &&
            line.source_label == previous[i].source_label) {
            line.left_phase_rad = previous[i].left_phase_rad;
            line.right_phase_rad = previous[i].right_phase_rad;
            used[i] = true; break;
        }
    }
}
void set_slopes(std::vector<ptm::CabinSpectralLine>& current,
                const std::vector<ptm::CabinSpectralLine>& next) {
    std::vector<bool> used(next.size(), false);
    for (auto& line : current) {
        line.frequency_slope_hz_per_second = 0.0;
        for (std::size_t i = 0; i < next.size(); ++i) {
            if (!used[i] && line.source_kind == next[i].source_kind &&
                line.source_label == next[i].source_label) {
                line.frequency_slope_hz_per_second =
                    (next[i].frequency_hz - line.frequency_hz) / block_seconds;
                used[i] = true; break;
            }
        }
    }
}
void advance_phases(std::vector<ptm::CabinSpectralLine>& lines) {
    for (auto& line : lines) {
        const double advance = 2.0 * std::numbers::pi *
            (line.frequency_hz * block_seconds +
             0.5 * line.frequency_slope_hz_per_second * block_seconds * block_seconds);
        line.left_phase_rad = std::remainder(line.left_phase_rad + advance, 2.0 * std::numbers::pi);
        line.right_phase_rad = std::remainder(line.right_phase_rad + advance, 2.0 * std::numbers::pi);
        line.frequency_hz += line.frequency_slope_hz_per_second * block_seconds;
        line.frequency_slope_hz_per_second = 0.0;
    }
}
ptm::PcmAudio render_block(const std::vector<ptm::CabinSpectralLine>& lines) {
    if (lines.empty()) {
        ptm::PcmAudio silence;
        silence.sample_rate_hz = sample_rate;
        silence.bits_per_sample = 16U;
        silence.interleaved_samples.assign(block_frames * 2U, 0);
        return silence;
    }
    ptm::PcmRenderConfig config;
    config.sample_rate_hz = sample_rate;
    config.duration_seconds = block_seconds;
    config.fade_in_seconds = 0.0;
    config.fade_out_seconds = 0.0;
    config.bits_per_sample = 16U;
    config.gain = 0.05;
    return ptm::render_stereo_pcm(lines, config);
}
std::vector<ptm::StereoFrame> to_frames(const ptm::PcmAudio& pcm) {
    std::vector<ptm::StereoFrame> frames(block_frames);
    constexpr float scale = 1.0F / 32767.0F;
    for (std::size_t i = 0; i < block_frames; ++i) {
        frames[i] = {static_cast<float>(pcm.interleaved_samples[i * 2U]) * scale,
                     static_cast<float>(pcm.interleaved_samples[i * 2U + 1U]) * scale};
    }
    return frames;
}
}

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--help") {
        std::cout << "usage: ptm_live_play <profile.json> [sample_rate_hz=48000]\n"
                  << "commands: master=EB|B8..B1|N|P1..P5; pwm_mode=asynchronous|synchronous|onepulse; quit\n"
                  << "speed and acceleration are computed by vehicle dynamics; direct speed/accel commands are disabled\n";
        return 0;
    }
    if (argc < 2 || argc > 3) {
        std::cerr << "usage: ptm_live_play <profile.json> [sample_rate_hz=48000]\n";
        return 2;
    }
    try {
        if (argc == 3 && std::stoul(argv[2]) != sample_rate)
            throw std::invalid_argument("live playback currently requires 48000 Hz");
        const auto profile = ptm::load_profile(argv[1]);
        const ptm::ElectricalModel electrical(profile);
        const ptm::AcousticModel acoustic;
        ptm::VehicleDynamics dynamics(profile, 20.0);
        ptm::SpscAudioRingBuffer ring(16384U);
        ptm::RealtimeAudioDevice device(ring, sample_rate);
        ptm::LiveControlState control;
        const ptm::PwmSchedule pwm_schedule{};
        ptm::PwmMode pwm_mode = ptm::PwmMode::Asynchronous;
        std::mutex control_mutex;
        std::atomic<bool> stop{false};
        std::atomic<std::uint64_t> generation{0};
        std::vector<ptm::CabinSpectralLine> active_lines;
        std::vector<ptm::StereoFrame> blended(block_frames);
        std::uint64_t seen_generation = 0U;
        std::size_t queued = 0U;
        double timeline = 0.0;
        std::uint64_t rendered_blocks = 0U;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);

        while (queued < 8192U && std::chrono::steady_clock::now() < deadline) {
            ptm::LiveControlState snapshot;
            { std::lock_guard<std::mutex> lock(control_mutex); snapshot = control; }
            const auto command = ptm::live_master_command(snapshot);
            const auto motion = dynamics.state();
            auto next_dynamics = dynamics;
            const auto next_motion = next_dynamics.step(command, block_seconds);
            const auto mode = operating_mode(command);
            const auto state = electrical.evaluate(
                {motion.speed_mps, 0.0, command.demand, mode}, timeline);
            const auto selected = ptm::select_pwm_schedule(pwm_schedule, state.electrical_frequency_hz, pwm_mode);
            auto inverter = profile.inverter;
            inverter.pwm_mode = selected.mode;
            inverter.carrier_frequency_hz = selected.carrier_frequency_hz;
            auto lines = acoustic.evaluate(state, profile.motor, inverter);
            inherit_phases(lines, active_lines);
            const auto next_state = electrical.evaluate(
                {next_motion.speed_mps, 0.0, command.demand, mode}, timeline + block_seconds);
            const auto next_pwm = ptm::select_pwm_schedule(pwm_schedule, next_state.electrical_frequency_hz, selected.mode);
            auto next_inverter = profile.inverter;
            next_inverter.pwm_mode = next_pwm.mode;
            next_inverter.carrier_frequency_hz = next_pwm.carrier_frequency_hz;
            const auto next_lines = acoustic.evaluate(next_state, profile.motor, next_inverter);
            set_slopes(lines, next_lines);
            auto frames = to_frames(render_block(lines));
            advance_phases(lines);
            const auto written = ring.write(frames.data(), frames.size());
            if (written != frames.size()) throw std::runtime_error("initial live audio ring prefill was incomplete");
            queued += written;
            active_lines = std::move(lines);
            dynamics = std::move(next_dynamics);
            pwm_mode = next_pwm.mode;
            timeline += block_seconds;
        }
        if (queued < 4096U) throw std::runtime_error("unable to prefill live audio ring");
        device.start();

        std::thread input_thread([&] {
            std::string line;
            while (std::getline(std::cin, line)) {
                if (line == "quit") { stop.store(true, std::memory_order_release); break; }
                try {
                    std::lock_guard<std::mutex> lock(control_mutex);
                    control = ptm::parse_live_control(line, control);
                    generation.fetch_add(1U, std::memory_order_release);
                    std::cout << "control accepted: master=" << control.master_position << '\n';
                } catch (const std::exception& error) {
                    std::cerr << "control rejected: " << error.what() << '\n';
                }
            }
            stop.store(true, std::memory_order_release);
        });

        while (!stop.load(std::memory_order_acquire)) {
            const auto free = ring.capacity_frames() - ring.available_frames();
            if (free < block_frames) { std::this_thread::sleep_for(std::chrono::milliseconds(1)); continue; }
            ptm::LiveControlState snapshot;
            std::uint64_t current_generation = 0U;
            { std::lock_guard<std::mutex> lock(control_mutex); snapshot = control;
              current_generation = generation.load(std::memory_order_acquire); }
            const auto command = ptm::live_master_command(snapshot);
            const auto motion = dynamics.state();
            auto next_dynamics = dynamics;
            const auto next_motion = next_dynamics.step(command, block_seconds);
            const auto mode = operating_mode(command);
            const auto state = electrical.evaluate(
                {motion.speed_mps, 0.0, command.demand, mode}, timeline);
            const auto selected = ptm::select_pwm_schedule(pwm_schedule, state.electrical_frequency_hz, pwm_mode);
            auto inverter = profile.inverter;
            inverter.pwm_mode = selected.mode;
            inverter.carrier_frequency_hz = selected.carrier_frequency_hz;
            auto lines = acoustic.evaluate(state, profile.motor, inverter);
            inherit_phases(lines, active_lines);
            const auto next_state = electrical.evaluate(
                {next_motion.speed_mps, 0.0, command.demand, mode}, timeline + block_seconds);
            const auto next_pwm = ptm::select_pwm_schedule(pwm_schedule, next_state.electrical_frequency_hz, selected.mode);
            auto next_inverter = profile.inverter;
            next_inverter.pwm_mode = next_pwm.mode;
            next_inverter.carrier_frequency_hz = next_pwm.carrier_frequency_hz;
            const auto next_lines = acoustic.evaluate(next_state, profile.motor, next_inverter);
            set_slopes(lines, next_lines);
            auto frames = to_frames(render_block(lines));
            if (seen_generation != UINT64_MAX && current_generation != seen_generation) {
                auto old_frames = to_frames(render_block(active_lines));
                ptm::crossfade_stereo_frames(old_frames.data(), frames.data(), blended.data(), transition_frames);
                std::copy(blended.begin(), blended.begin() + static_cast<std::ptrdiff_t>(transition_frames), frames.begin());
            }
            if (ring.write(frames.data(), frames.size()) != frames.size()) continue;
            advance_phases(lines);
            active_lines = std::move(lines);
            dynamics = std::move(next_dynamics);
            pwm_mode = next_pwm.mode;
            seen_generation = current_generation;
            timeline += block_seconds;
            ++rendered_blocks;
        }

        input_thread.join();
        ring.mark_finished();
        const auto drain_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (ring.available_frames() != 0U && std::chrono::steady_clock::now() < drain_deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        const bool drained = ring.available_frames() == 0U;
        device.stop();
        const auto final_motion = dynamics.state();
        std::cout << "speed_mps=" << final_motion.speed_mps
                  << " acceleration_mps2=" << final_motion.acceleration_mps2
                  << " rendered_blocks=" << rendered_blocks << " callbacks=" << device.callback_count()
                  << " callback_max_ns=" << device.max_callback_time_ns()
                  << " underrun_frames=" << ring.underrun_frames()
                  << " overrun_frames=" << ring.overrun_frames()
                  << " drained=" << (drained ? "true" : "false") << '\n';
        return drained && ring.underrun_frames() == 0U && ring.overrun_frames() == 0U ? 0 : 3;
    } catch (const std::exception& error) {
        std::cerr << "live playback error: " << error.what() << '\n';
        return 1;
    }
}
