#include "ptm/acoustic_model.hpp"
#include "ptm/electrical_model.hpp"
#include "ptm/live_control.hpp"
#include "ptm/pcm_renderer.hpp"
#include "ptm/profile.hpp"
#include "ptm/realtime_audio.hpp"
#include "ptm/vehicle_dynamics.hpp"
#include <httplib.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iostream>
#include <mutex>
#include <numbers>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {
using json = nlohmann::json;
constexpr std::uint32_t sample_rate = 48000U;
constexpr std::size_t block_frames = 480U;
constexpr std::size_t transition_frames = 128U;

std::string pwm_mode_name(ptm::PwmMode mode) {
    switch (mode) {
    case ptm::PwmMode::Sinusoidal: return "sinusoidal";
    case ptm::PwmMode::Asynchronous: return "asynchronous";
    case ptm::PwmMode::Synchronous: return "synchronous";
    case ptm::PwmMode::Overmodulation: return "overmodulation";
    case ptm::PwmMode::OnePulse: return "onepulse";
    }
    return "asynchronous";
}
ptm::PwmMode parse_pwm_mode(const std::string& value) {
    if (value == "sinusoidal") return ptm::PwmMode::Sinusoidal;
    if (value == "asynchronous") return ptm::PwmMode::Asynchronous;
    if (value == "synchronous") return ptm::PwmMode::Synchronous;
    if (value == "overmodulation") return ptm::PwmMode::Overmodulation;
    if (value == "onepulse") return ptm::PwmMode::OnePulse;
    throw std::invalid_argument("pwm_mode must be sinusoidal, asynchronous, synchronous, overmodulation or onepulse");
}

std::string mode_name(ptm::OperatingMode mode) {
    switch (mode) {
    case ptm::OperatingMode::Motoring: return "motoring";
    case ptm::OperatingMode::Coast: return "coast";
    case ptm::OperatingMode::ElectricBraking: return "brake";
    }
    return "motoring";
}

void inherit_continuous_phases(std::vector<ptm::CabinSpectralLine>& next,
                               const std::vector<ptm::CabinSpectralLine>& previous) {
    std::vector<bool> used(previous.size(), false);
    for (auto& line : next) {
        for (std::size_t i = 0; i < previous.size(); ++i) {
            if (!used[i] && line.source_kind == previous[i].source_kind && line.source_label == previous[i].source_label) {
                line.left_phase_rad = previous[i].left_phase_rad;
                line.right_phase_rad = previous[i].right_phase_rad;
                used[i] = true;
                break;
            }
        }
    }
}

void set_frequency_slopes(std::vector<ptm::CabinSpectralLine>& current,
                          const std::vector<ptm::CabinSpectralLine>& next) {
    constexpr double block_seconds = static_cast<double>(block_frames) / sample_rate;
    std::vector<bool> used(next.size(), false);
    for (auto& line : current) {
        line.frequency_slope_hz_per_second = 0.0;
        for (std::size_t i = 0; i < next.size(); ++i) {
            if (!used[i] && line.source_kind == next[i].source_kind &&
                line.source_label == next[i].source_label) {
                line.frequency_slope_hz_per_second =
                    (next[i].frequency_hz - line.frequency_hz) / block_seconds;
                used[i] = true;
                break;
            }
        }
    }
}

void advance_continuous_phases(std::vector<ptm::CabinSpectralLine>& lines) {
    constexpr double block_seconds = static_cast<double>(block_frames) / sample_rate;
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
    ptm::PcmAudio pcm;
    pcm.sample_rate_hz = sample_rate;
    pcm.bits_per_sample = 16U;
    if (lines.empty()) {
        pcm.interleaved_samples.assign(block_frames * 2U, 0);
        return pcm;
    }
    ptm::PcmRenderConfig config;
    config.sample_rate_hz = sample_rate;
    config.duration_seconds = static_cast<double>(block_frames) / sample_rate;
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

const char* page = R"HTML(<!doctype html>
<html lang="ja"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Physics Train Motorgen</title>
<style>
:root{color-scheme:dark;font-family:system-ui,sans-serif;background:#10151d;color:#e8edf5}
body{margin:0 auto;padding:24px;max-width:860px}.panel{background:#1a2330;border:1px solid #344255;border-radius:14px;padding:20px;margin:14px 0}
h1{font-size:1.5rem;margin:0 0 8px}.muted{color:#9eacbd}.control{display:grid;grid-template-columns:1fr 110px;gap:12px;align-items:center;margin:18px 0}
label{font-weight:600}input[type=range]{width:100%;accent-color:#65b7ff}input[type=number],select{width:100%;box-sizing:border-box;background:#101923;color:#fff;border:1px solid #53647a;border-radius:8px;padding:9px}
.modes,.actions{display:flex;gap:10px;flex-wrap:wrap}button{border:0;border-radius:9px;padding:11px 18px;background:#276da8;color:white;font-weight:700;cursor:pointer}button.stop{background:#a43e48}
.status{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}.metric{background:#101923;border-radius:8px;padding:12px}.metric b{display:block;font-size:1.3rem;margin-top:4px}
@media(max-width:560px){body{padding:14px}.status{grid-template-columns:1fr 1fr}.control{grid-template-columns:1fr 90px}}
</style></head><body>
<h1>Physics Train Motorgen</h1><div class="muted">ローカル・ライブ運転コントロール / 48 kHz stereo</div>
<section class="panel"><h2>運転条件</h2>
<div class="control"><label for="master">マスコン位置</label><select id="master">
<option value="EB">EB 非常ブレーキ</option>
<option value="B8">B8 常用ブレーキ最大</option><option value="B7">B7</option><option value="B6">B6</option><option value="B5">B5</option><option value="B4">B4</option><option value="B3">B3</option><option value="B2">B2</option><option value="B1">B1 常用ブレーキ最小</option>
<option value="N">N 中立</option>
<option value="P1">P1</option><option value="P2">P2</option><option value="P3" selected>P3</option><option value="P4">P4</option><option value="P5">P5 力行最大</option>
</select></div>
<p class="muted">速度・加速度は車両運動モデルの計算結果です。ブレーキから力行へ移る場合はNを経由し、EB解除もNで行います。</p>
<section class="panel"><h2>PWM / インバーター</h2>
<div class="control"><label for="pwmMode">変調方式</label><select id="pwmMode">
<option value="asynchronous">非同期PWM</option><option value="synchronous">同期PWM</option>
<option value="overmodulation">過変調</option><option value="onepulse">1パルス</option><option value="sinusoidal">正弦波平均モデル</option></select></div>
<div class="control"><div><label for="carrier">キャリア周波数 (Hz)</label><input id="carrier" type="range" min="300" max="12000" step="50" value="900"></div><input id="carrierN" type="number" min="300" max="12000" step="50" value="900"></div>
<div class="control"><div><label for="pulseRatio">同期パルス比 (奇数)</label><input id="pulseRatio" type="range" min="3" max="31" step="2" value="15"></div><input id="pulseRatioN" type="number" min="3" max="31" step="2" value="15"></div>
<p class="muted">同期PWMではキャリア周波数 = 電気周波数 × パルス比として扱います。</p>
</section>
<div class="actions"><button id="apply">設定を反映</button><button class="stop" id="stop">再生停止</button></div><p id="message" class="muted">接続中...</p>
</section>
<section class="panel"><h2>再生・診断状態</h2><div class="status">
<div class="metric">再生状態<b id="playing">起動中</b></div>
<div class="metric">速度<b id="speedValue">0 km/h</b></div>
<div class="metric">加速度<b id="accelValue">0 m/s²</b></div>
<div class="metric">力行力<b id="tractionValue">0 N</b></div>
<div class="metric">アンダーラン<b id="under">0</b></div>
<div class="metric">オーバーラン<b id="over">0</b></div>
<div class="metric">コールバック数<b id="callbacks">0</b></div>
<div class="metric">最大コールバック時間<b id="callbackNs">0 µs</b></div>
<div class="metric">生成ブロック<b id="blocks">0</b></div>
</div></section>
<script>
const el=id=>document.getElementById(id);
for(const key of ['carrier','pulseRatio']){
 const r=el(key),n=el(key+'N');
 r.addEventListener('input',()=>n.value=r.value);
 n.addEventListener('input',()=>r.value=n.value);
}
async function apply(){
 const body={master_position:el('master').value,
 pwm_mode:el('pwmMode').value,carrier_frequency_hz:Number(el('carrierN').value),pulse_ratio:Number(el('pulseRatioN').value)};
 try{const r=await fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});const d=await r.json();el('message').textContent=r.ok?'設定を反映しました':(d.error||'設定エラー');}
 catch(e){el('message').textContent='接続エラー: '+e;}
}
el('apply').addEventListener('click',apply);
el('stop').addEventListener('click',async()=>{await fetch('/api/stop',{method:'POST'});el('message').textContent='停止要求を送信しました';});
async function refresh(){
 try{const r=await fetch('/api/state',{cache:'no-store'});const s=await r.json();
 el('playing').textContent=s.playing?'再生中':'停止';
 el('speedValue').textContent=Number(s.speed_kmh).toFixed(1)+' km/h';
 el('accelValue').textContent=Number(s.acceleration_mps2).toFixed(3)+' m/s²';
 el('tractionValue').textContent=Math.round(s.tractive_force_n).toLocaleString()+' N';
 el('under').textContent=s.underrun_frames;
 el('over').textContent=s.overrun_frames;el('callbacks').textContent=s.callbacks;
 el('callbackNs').textContent=(s.callback_max_ns/1000).toFixed(2)+' µs';el('blocks').textContent=s.rendered_blocks;
 }catch(e){el('playing').textContent='切断';}
}
async function loadInitial(){
 try{const r=await fetch('/api/state',{cache:'no-store'});const s=await r.json();
 el('master').value=s.master_position;el('pwmMode').value=s.pwm_mode;
 el('carrier').value=el('carrierN').value=s.carrier_frequency_hz;
 el('pulseRatio').value=el('pulseRatioN').value=s.pulse_ratio;
 }catch(e){el('message').textContent='初期状態取得エラー: '+e;}
}
loadInitial();refresh();setInterval(refresh,500);
</script></body></html>)HTML";
}

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--help") {
        std::cout << "usage: ptm_live_gui <profile.json> [port=8765]\n"
                  << "opens a loopback-only browser control panel at http://127.0.0.1:<port>/\n";
        return 0;
    }
    if (argc < 2 || argc > 3) {
        std::cerr << "usage: ptm_live_gui <profile.json> [port=8765]\n";
        return 2;
    }

    try {
        const int port = argc == 3 ? std::stoi(argv[2]) : 8765;
        if (port < 1024 || port > 65535) throw std::invalid_argument("port must be in [1024,65535]");
        const auto profile = ptm::load_profile(argv[1]);
        const ptm::ElectricalModel electrical(profile);
        const ptm::AcousticModel acoustic;
        ptm::SpscAudioRingBuffer ring(16384U);
        ptm::RealtimeAudioDevice device(ring, sample_rate);
        ptm::LiveControlState control;
        ptm::VehicleDynamics dynamics(profile, 20.0);
        ptm::VehicleMotionState motion = dynamics.state();
        std::mutex control_mutex;
        std::atomic<bool> stop{false};
        std::atomic<bool> stop_requested{false};
        std::atomic<std::uint64_t> generation{0};
        std::atomic<std::uint64_t> rendered_blocks{0};

        std::vector<ptm::CabinSpectralLine> active_lines;
        std::vector<ptm::StereoFrame> blended(block_frames);
        std::uint64_t seen_generation = 0U;
        std::size_t queued = 0U;
        double timeline = 0.0;
        const auto prefill_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (queued < 8192U && std::chrono::steady_clock::now() < prefill_deadline) {
            ptm::LiveControlState snapshot;
            { std::lock_guard<std::mutex> lock(control_mutex); snapshot = control; }
            const auto command = ptm::live_master_command(snapshot);
            const auto current_motion = dynamics.state();
            auto next_dynamics = dynamics;
            const auto next_motion = next_dynamics.step(command, static_cast<double>(block_frames) / sample_rate);
            const auto mode = command.action == ptm::MasterControllerAction::Power
                ? ptm::OperatingMode::Motoring
                : (command.action == ptm::MasterControllerAction::Neutral
                    ? ptm::OperatingMode::Coast : ptm::OperatingMode::ElectricBraking);
            const auto operating = electrical.evaluate(
                {current_motion.speed_mps, current_motion.acceleration_mps2, command.demand, mode}, timeline);
            auto runtime_inverter = profile.inverter;
            runtime_inverter.pwm_mode = snapshot.pwm_mode;
            runtime_inverter.carrier_frequency_hz = snapshot.pwm_mode == ptm::PwmMode::Synchronous
                ? std::max(1.0, operating.electrical_frequency_hz) * snapshot.pulse_ratio
                : snapshot.carrier_frequency_hz;
            auto lines = acoustic.evaluate(operating, profile.motor, runtime_inverter);
            if (!active_lines.empty()) inherit_continuous_phases(lines, active_lines);
            const double block_seconds = static_cast<double>(block_frames) / sample_rate;
            const auto next_operating = electrical.evaluate(
                {next_motion.speed_mps, next_motion.acceleration_mps2, command.demand, mode}, timeline + block_seconds);
            auto next_inverter = runtime_inverter;
            if (snapshot.pwm_mode == ptm::PwmMode::Synchronous)
                next_inverter.carrier_frequency_hz = std::max(1.0, next_operating.electrical_frequency_hz) * snapshot.pulse_ratio;
            auto next_lines = acoustic.evaluate(next_operating, profile.motor, next_inverter);
            set_frequency_slopes(lines, next_lines);
            auto frames = to_frames(render_block(lines));
            const auto written = ring.write(frames.data(), frames.size());
            queued += written;
            if (written == frames.size()) {
                advance_continuous_phases(lines);
                dynamics = std::move(next_dynamics);
                motion = dynamics.state();
            }
            active_lines = std::move(lines);
            timeline += static_cast<double>(written) / sample_rate;
        }
        if (queued < 4096U) throw std::runtime_error("unable to prefill live audio ring");
        device.start();

        std::thread producer([&] {
            while (!stop.load(std::memory_order_acquire)) {
                const auto free = ring.capacity_frames() - ring.available_frames();
                if (free < block_frames) { std::this_thread::sleep_for(std::chrono::milliseconds(1)); continue; }
                ptm::LiveControlState snapshot;
                std::uint64_t current_generation = 0U;
                { std::lock_guard<std::mutex> lock(control_mutex); snapshot = control;
                  current_generation = generation.load(std::memory_order_acquire); }
                const auto command = ptm::live_master_command(snapshot);
                const auto current_motion = dynamics.state();
                auto next_dynamics = dynamics;
                const auto next_motion = next_dynamics.step(command, static_cast<double>(block_frames) / sample_rate);
                const auto mode = command.action == ptm::MasterControllerAction::Power
                    ? ptm::OperatingMode::Motoring
                    : (command.action == ptm::MasterControllerAction::Neutral
                        ? ptm::OperatingMode::Coast : ptm::OperatingMode::ElectricBraking);
                const auto operating = electrical.evaluate(
                    {current_motion.speed_mps, current_motion.acceleration_mps2, command.demand, mode}, timeline);
                auto runtime_inverter = profile.inverter;
                runtime_inverter.pwm_mode = snapshot.pwm_mode;
                runtime_inverter.carrier_frequency_hz = snapshot.pwm_mode == ptm::PwmMode::Synchronous
                    ? std::max(1.0, operating.electrical_frequency_hz) * snapshot.pulse_ratio
                    : snapshot.carrier_frequency_hz;
                auto lines = acoustic.evaluate(operating, profile.motor, runtime_inverter);
                inherit_continuous_phases(lines, active_lines);
                const double block_seconds = static_cast<double>(block_frames) / sample_rate;
                const auto next_operating = electrical.evaluate(
                    {next_motion.speed_mps, next_motion.acceleration_mps2, command.demand, mode}, timeline + block_seconds);
                auto next_inverter = runtime_inverter;
                if (snapshot.pwm_mode == ptm::PwmMode::Synchronous)
                    next_inverter.carrier_frequency_hz = std::max(1.0, next_operating.electrical_frequency_hz) * snapshot.pulse_ratio;
                auto next_lines = acoustic.evaluate(next_operating, profile.motor, next_inverter);
                set_frequency_slopes(lines, next_lines);
                auto frames = to_frames(render_block(lines));
                if (current_generation != seen_generation) {
                    auto old_frames = to_frames(render_block(active_lines));
                    ptm::crossfade_stereo_frames(old_frames.data(), frames.data(), blended.data(), transition_frames);
                    std::copy(blended.begin(), blended.begin() + static_cast<std::ptrdiff_t>(transition_frames), frames.begin());
                }
                if (ring.write(frames.data(), frames.size()) != frames.size()) continue;
                advance_continuous_phases(lines);
                dynamics = std::move(next_dynamics);
                { std::lock_guard<std::mutex> lock(control_mutex); motion = dynamics.state(); }
                active_lines = std::move(lines);
                seen_generation = current_generation;
                timeline += static_cast<double>(block_frames) / sample_rate;
                rendered_blocks.fetch_add(1U, std::memory_order_relaxed);
            }
        });

        httplib::Server server;
        server.Get("/", [](const httplib::Request&, httplib::Response& response) {
            response.set_content(page, "text/html; charset=utf-8");
            response.set_header("Cache-Control", "no-store");
        });
        server.Get("/api/state", [&](const httplib::Request&, httplib::Response& response) {
            ptm::LiveControlState snapshot;
            { std::lock_guard<std::mutex> lock(control_mutex); snapshot = control; }
            ptm::VehicleMotionState current_motion;
            { std::lock_guard<std::mutex> lock(control_mutex); current_motion = motion; }
            const json state{{"playing", !stop.load(std::memory_order_acquire)},
                             {"speed_mps", current_motion.speed_mps},
                             {"speed_kmh", current_motion.speed_mps * 3.6},
                             {"acceleration_mps2", current_motion.acceleration_mps2},
                             {"master_position", snapshot.master_position},
                             {"tractive_force_n", current_motion.tractive_force_n},
                             {"electric_brake_force_n", current_motion.electric_brake_force_n},
                             {"mechanical_brake_force_n", current_motion.mechanical_brake_force_n},
                             {"pwm_mode", pwm_mode_name(snapshot.pwm_mode)},
                             {"carrier_frequency_hz", snapshot.carrier_frequency_hz},
                             {"pulse_ratio", snapshot.pulse_ratio},
                             {"underrun_frames", ring.underrun_frames()},
                             {"overrun_frames", ring.overrun_frames()},
                             {"callbacks", device.callback_count()},
                             {"callback_max_ns", device.max_callback_time_ns()},
                             {"rendered_blocks", rendered_blocks.load(std::memory_order_relaxed)}};
            response.set_content(state.dump(), "application/json");
            response.set_header("Cache-Control", "no-store");
        });
        server.Post("/api/control", [&](const httplib::Request& request, httplib::Response& response) {
            try {
                const auto body = json::parse(request.body);
                std::lock_guard<std::mutex> lock(control_mutex);
                auto next = control;
                if (body.contains("master_position")) {
                    const auto position = body.at("master_position").get<std::string>();
                    next = ptm::parse_live_control("master=" + position, std::move(next));
                }
                if (body.contains("pwm_mode")) next.pwm_mode = parse_pwm_mode(body.at("pwm_mode").get<std::string>());
                if (body.contains("carrier_frequency_hz")) next.carrier_frequency_hz = body.at("carrier_frequency_hz").get<double>();
                if (body.contains("pulse_ratio")) next.pulse_ratio = body.at("pulse_ratio").get<int>();
                ptm::validate_live_control(next);
                control = next;
                generation.fetch_add(1U, std::memory_order_release);
                response.set_content(json{{"accepted", true}}.dump(), "application/json");
            } catch (const std::exception& error) {
                response.status = 400;
                response.set_content(json{{"error", error.what()}}.dump(), "application/json");
            }
        });
        server.Post("/api/stop", [&](const httplib::Request&, httplib::Response& response) {
            response.set_content(R"({"stopping":true})", "application/json");
            stop_requested.store(true, std::memory_order_release);
            stop.store(true, std::memory_order_release);
            server.stop();
        });

        std::cout << "PTM live GUI: http://127.0.0.1:" << port << "/\n"
                  << "This server is bound to loopback only. Press Ctrl+C to stop.\n";
        const bool listening = server.listen("127.0.0.1", port);
        stop.store(true, std::memory_order_release);
        if (producer.joinable()) producer.join();
        ring.mark_finished();
        const auto drain_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (ring.available_frames() != 0U && std::chrono::steady_clock::now() < drain_deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        const bool drained = ring.available_frames() == 0U;
        device.stop();
        std::cout << "rendered_blocks=" << rendered_blocks.load()
                  << " callbacks=" << device.callback_count()
                  << " callback_max_ns=" << device.max_callback_time_ns()
                  << " underrun_frames=" << ring.underrun_frames()
                  << " overrun_frames=" << ring.overrun_frames()
                  << " drained=" << (drained ? "true" : "false") << '\n';
        return (listening || stop_requested.load(std::memory_order_acquire)) && drained ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << "live GUI error: " << error.what() << '\n';
        return 1;
    }
}
