#include "ptm/acoustic_model.hpp"
#include "ptm/electrical_model.hpp"
#include "ptm/live_control.hpp"
#include "ptm/pwm_schedule.hpp"
#include "ptm/pcm_renderer.hpp"
#include "ptm/streaming_pcm_renderer.hpp"
#include "ptm/profile.hpp"
#include "ptm/realtime_audio.hpp"
#include "ptm/vehicle_dynamics.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <mutex>
#include <numbers>
#include <string>
#include <stdexcept>
#include <thread>
#include <vector>

#if defined(_WIN32)
#define PTM_API extern "C" __declspec(dllexport)
#else
#define PTM_API extern "C" __attribute__((visibility("default")))
#endif

namespace {
constexpr std::uint32_t sample_rate = 48000;
constexpr std::size_t block_frames = 480;
constexpr double block_seconds = 0.01;

struct Snapshot {
    double time_seconds{};
    double speed_mps{};
    double acceleration_mps2{};
    double tractive_force_n{};
    double electric_brake_force_n{};
    double mechanical_brake_force_n{};
    double resistance_force_n{};
    double electrical_frequency_hz{};
    double torque_nm{};
    double current_a{};
    double carrier_frequency_hz{};
    std::uint64_t callbacks{};
    std::uint64_t callback_max_ns{};
    std::uint64_t underrun_frames{};
    std::uint64_t overrun_frames{};
    double flux_wb{};
    double pcm_peak{};
    double pcm_rms{};
    double pcm_max_sample_jump{};
    double pcm_max_delta_jump{};
    std::uint64_t pcm_non_finite_samples{};
    double callback_output_max_sample_jump{};
    double callback_output_max_delta_jump{};
    std::uint64_t callback_output_non_finite_samples{};
    int pwm_mode{};
    int running{};
};

int mode_number(ptm::PwmMode mode) {
    switch (mode) {
    case ptm::PwmMode::Asynchronous: return 0;
    case ptm::PwmMode::Synchronous: return 1;
    case ptm::PwmMode::OnePulse: return 2;
    case ptm::PwmMode::Sinusoidal: return 3;
    case ptm::PwmMode::Overmodulation: return 4;
    }
    return 0;
}

class Engine {
public:
    explicit Engine(const char* profile_path)
        : profile_(ptm::load_profile(profile_path)),
          electrical_(profile_), dynamics_(profile_), stream_renderer_(sample_rate, 0.05), ring_(32768), device_(ring_) {
        ptm::validate_profile(profile_);
        control_.master_position = "N";
        snapshot_.carrier_frequency_hz = profile_.inverter.carrier_frequency_hz;
    }

    ~Engine() { stop(); }

    void start() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (started_) return;
        std::vector<ptm::StereoFrame> silence(8192);
        if (ring_.write(silence.data(), silence.size()) != silence.size())
            throw std::runtime_error("audio ring prefill failed");
        device_.start();
        stop_.store(false, std::memory_order_release);
        worker_ = std::thread([this] { run(); });
        started_ = true;
        snapshot_.running = 1;
    }

    void stop() noexcept {
        stop_.store(true, std::memory_order_release);
        if (worker_.joinable()) worker_.join();
        if (started_) {
            ring_.mark_finished();
            device_.stop();
            started_ = false;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot_.running = 0;
    }

    void set_master(const char* label) {
        std::lock_guard<std::mutex> lock(mutex_);
        control_ = ptm::parse_live_control(std::string("master=") + label, control_);
    }

    void set_schedule(double async_to_sync, double sync_to_onepulse, double hysteresis,
                      double carrier, int pulse_ratio) {
        ptm::PwmSchedule next{async_to_sync, sync_to_onepulse, hysteresis, carrier, pulse_ratio};
        ptm::validate_pwm_schedule(next);
        std::lock_guard<std::mutex> lock(mutex_);
        schedule_ = next;
    }

    Snapshot snapshot() {
        std::lock_guard<std::mutex> lock(mutex_);
        auto out = snapshot_;
        out.callbacks = device_.callback_count();
        out.callback_max_ns = device_.max_callback_time_ns();
        out.underrun_frames = ring_.underrun_frames();
        out.overrun_frames = ring_.overrun_frames();
        out.callback_output_max_sample_jump = device_.callback_output_max_sample_jump();
        out.callback_output_max_delta_jump = device_.callback_output_max_delta_jump();
        out.callback_output_non_finite_samples = device_.callback_output_non_finite_samples();
        out.running = device_.is_running() ? 1 : 0;
        return out;
    }

private:
    void run() noexcept {
        auto next_tick = std::chrono::steady_clock::now();
        double timeline = 0.0;
        while (!stop_.load(std::memory_order_acquire)) {
            next_tick += std::chrono::milliseconds(10);
            try {
                ptm::LiveControlState control;
                ptm::PwmSchedule schedule;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    control = control_;
                    schedule = schedule_;
                }
                const auto command = ptm::live_master_command(control);
                const auto motion = dynamics_.step(command, block_seconds);
                const auto op_mode =
                    command.action == ptm::MasterControllerAction::Power ? ptm::OperatingMode::Motoring :
                    (command.action == ptm::MasterControllerAction::ServiceBrake ||
                     command.action == ptm::MasterControllerAction::EmergencyBrake)
                        ? ptm::OperatingMode::ElectricBraking : ptm::OperatingMode::Coast;
                const auto electrical_state = electrical_.evaluate(
                    {motion.speed_mps, 0.0, command.demand, op_mode}, timeline);
                const auto pwm = ptm::select_pwm_schedule(schedule,
                    electrical_state.electrical_frequency_hz, pwm_mode_);
                auto inverter = profile_.inverter;
                inverter.pwm_mode = pwm.mode;
                inverter.carrier_frequency_hz = std::max(1.0, pwm.carrier_frequency_hz);
                auto lines = acoustic_.evaluate(electrical_state, profile_.motor, inverter);
                const auto pcm_frames = stream_renderer_.render(lines, block_frames);
                std::vector<ptm::StereoFrame> frames;
                frames.reserve(pcm_frames.size());
                for (const auto& frame : pcm_frames) frames.push_back({frame[0], frame[1]});
                const auto& pcm = stream_renderer_.diagnostics();
                while (!stop_.load(std::memory_order_acquire) &&
                       ring_.available_frames() + frames.size() > ring_.capacity_frames())
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                if (stop_.load(std::memory_order_acquire)) break;
                (void)ring_.write(frames.data(), frames.size());
                pwm_mode_ = pwm.mode;
                timeline += block_seconds;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    snapshot_.time_seconds = motion.time_seconds;
                    snapshot_.speed_mps = motion.speed_mps;
                    snapshot_.acceleration_mps2 = motion.acceleration_mps2;
                    snapshot_.tractive_force_n = motion.tractive_force_n;
                    snapshot_.electric_brake_force_n = motion.electric_brake_force_n;
                    snapshot_.mechanical_brake_force_n = motion.mechanical_brake_force_n;
                    snapshot_.resistance_force_n = motion.resistance_force_n;
                    snapshot_.electrical_frequency_hz = electrical_state.electrical_frequency_hz;
                    snapshot_.torque_nm = electrical_state.estimated_torque_nm;
                    snapshot_.current_a = electrical_state.estimated_current_rms_a;
                    snapshot_.flux_wb = electrical_state.stator_flux_wb;
                    snapshot_.pcm_peak = pcm.peak;
                    snapshot_.pcm_rms = pcm.rms;
                    snapshot_.pcm_max_sample_jump = pcm.max_sample_jump;
                    snapshot_.pcm_max_delta_jump = pcm.max_delta_jump;
                    snapshot_.pcm_non_finite_samples = pcm.non_finite_samples;
                    snapshot_.carrier_frequency_hz = pwm.carrier_frequency_hz;
                    snapshot_.pwm_mode = mode_number(pwm.mode);
                }
            } catch (...) {
                stop_.store(true, std::memory_order_release);
                break;
            }
            std::this_thread::sleep_until(next_tick);
        }
    }

    ptm::VehicleProfile profile_;
    ptm::ElectricalModel electrical_;
    ptm::AcousticModel acoustic_;
    ptm::VehicleDynamics dynamics_;
    ptm::StreamingPcmRenderer stream_renderer_;
    ptm::SpscAudioRingBuffer ring_;
    ptm::RealtimeAudioDevice device_;
    mutable std::mutex mutex_;
    ptm::LiveControlState control_;
    ptm::PwmSchedule schedule_;
    ptm::PwmMode pwm_mode_{ptm::PwmMode::Asynchronous};
    Snapshot snapshot_{};
    std::atomic<bool> stop_{false};
    std::thread worker_;
    bool started_{false};
};

thread_local std::string last_error;
}

PTM_API void* ptm_engine_create(const char* profile_path) {
    try {
        if (!profile_path || !*profile_path) throw std::invalid_argument("profile path is empty");
        last_error.clear();
        auto* engine = new Engine(profile_path);
        engine->start();
        return engine;
    } catch (const std::exception& e) {
        last_error = e.what();
        return nullptr;
    } catch (...) {
        last_error = "unknown native engine initialization error";
        return nullptr;
    }
}

PTM_API void ptm_engine_destroy(void* handle) {
    delete static_cast<Engine*>(handle);
}

PTM_API int ptm_engine_set_master(void* handle, const char* label) {
    try {
        if (!handle || !label) throw std::invalid_argument("engine handle or master label is null");
        static_cast<Engine*>(handle)->set_master(label);
        last_error.clear();
        return 1;
    } catch (const std::exception& e) {
        last_error = e.what();
        return 0;
    }
}

PTM_API int ptm_engine_set_pwm_schedule(void* handle, double a, double b, double h,
                                         double carrier, int ratio) {
    try {
        if (!handle) throw std::invalid_argument("engine handle is null");
        static_cast<Engine*>(handle)->set_schedule(a, b, h, carrier, ratio);
        last_error.clear();
        return 1;
    } catch (const std::exception& e) {
        last_error = e.what();
        return 0;
    }
}

PTM_API int ptm_engine_get_snapshot(void* handle, Snapshot* output) {
    try {
        if (!handle || !output) throw std::invalid_argument("engine handle or snapshot output is null");
        *output = static_cast<Engine*>(handle)->snapshot();
        last_error.clear();
        return 1;
    } catch (const std::exception& e) {
        last_error = e.what();
        return 0;
    }
}

PTM_API const char* ptm_engine_last_error() { return last_error.c_str(); }
