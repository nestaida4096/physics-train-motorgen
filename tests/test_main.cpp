#include "ptm/electrical_model.hpp"
#include "ptm/profile.hpp"
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

static void req(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}
static void finite_state(const ptm::ElectricalState& state) {
    req(std::isfinite(state.electrical_frequency_hz), "finite electrical frequency");
    req(std::isfinite(state.fundamental_line_voltage_rms_v), "finite voltage");
    req(std::isfinite(state.synchronous_speed_rad_s), "finite synchronous speed");
    req(std::isfinite(state.estimated_torque_nm), "finite torque");
    req(std::isfinite(state.estimated_current_rms_a), "finite current");
    req(std::isfinite(state.stator_flux_wb), "finite flux");
    for (double value : state.phase_voltage_v) req(std::isfinite(value), "finite phase voltage");
}
static int transitions(const std::vector<ptm::SimulationSample>& samples, std::size_t phase) {
    int count = 0;
    for (std::size_t i = 1; i < samples.size(); ++i)
        if (samples[i].state.phase_switch_state[phase] != samples[i-1].state.phase_switch_state[phase]) ++count;
    return count;
}
int main() {
 try {
    ptm::VehicleProfile profile;
    ptm::validate_profile(profile);
    ptm::ElectricalModel induction(profile);
    const ptm::OperatingPoint point{20.0, 0.0, 0.5, ptm::OperatingMode::Motoring};
    const auto base = induction.evaluate(point, 0.0001);
    req(base.electrical_frequency_hz > 0.0, "IM frequency");

    // Independent closed-form reference points (documented in docs/PHASE1_REFERENCE.md).
    // The reference values were evaluated separately from ElectricalModel for the default profile.
    req(std::abs(base.estimated_torque_nm - 193.3225237602146) < 1e-6,
        "induction torque closed-form reference");
    req(std::abs(base.estimated_current_rms_a - 83.69587620811632) < 1e-6,
        "induction current closed-form reference");
    req(std::abs(base.stator_flux_wb - 0.6601171875) < 1e-9,
        "induction flux reference");
    const auto induction_high = induction.evaluate({40.0, 0.0, 0.7, ptm::OperatingMode::Motoring}, 0.0001);
    req(std::abs(induction_high.estimated_torque_nm - 238.75810725911145) < 1e-6,
        "induction high-load torque reference");
    req(std::abs(induction_high.estimated_current_rms_a - 142.42758591146986) < 1e-6,
        "induction high-load current reference");
    req(std::abs(induction_high.stator_flux_wb - 0.45878984375) < 1e-9,
        "induction high-load flux reference");

    req(base.estimated_current_rms_a > 0.0, "IM current");
    req(base.estimated_torque_nm > 0.0, "IM torque");
    req(base.estimated_slip > 0.0 && base.estimated_slip < 1.0, "IM slip");
    const double wheel_omega = 20.0 * 2.0 / profile.wheel_diameter_m;
    const double motor_rpm = wheel_omega * profile.gear_ratio * 60.0 / (2.0 * std::numbers::pi);
    const double reference_rotor_hz = motor_rpm * profile.motor.pole_pairs / 60.0;
    const double reference_slip = profile.motor.rated_slip * point.notch;
    const double reference_stator_hz = reference_rotor_hz / (1.0 - reference_slip);
    req(std::abs(base.electrical_frequency_hz - reference_stator_hz) < 1e-9,
        "induction kinematic reference frequency");
    req(std::abs(base.synchronous_speed_rad_s -
        2.0 * std::numbers::pi * reference_stator_hz / profile.motor.pole_pairs) < 1e-9,
        "synchronous speed reference");

    const auto braking = induction.evaluate({20,0,0.5,ptm::OperatingMode::ElectricBraking},0.0001);
    req(braking.estimated_torque_nm < 0.0, "IM braking sign");
    const auto coast = induction.evaluate({20,0,0,ptm::OperatingMode::Coast},0.0001);
    req(coast.estimated_torque_nm == 0.0 && coast.estimated_current_rms_a == 0.0, "coast");
    const auto stopped = induction.evaluate({0,0,0.5,ptm::OperatingMode::Motoring},0.0001);
    req(stopped.electrical_frequency_hz == 0.0 && stopped.estimated_torque_nm == 0.0, "zero-speed boundary");

    const auto accelerated = induction.evaluate({10,2,0.5,ptm::OperatingMode::Motoring},1.0);
    const auto unaccelerated = induction.evaluate({10,0,0.5,ptm::OperatingMode::Motoring},1.0);
    req(accelerated.electrical_frequency_hz > unaccelerated.electrical_frequency_hz,
        "acceleration changes projected speed and electrical frequency");

    auto high_slip_profile = profile;
    high_slip_profile.motor.rated_slip = 0.08;
    const auto high_slip = ptm::ElectricalModel(high_slip_profile).evaluate(point,0.0001);
    req(high_slip.estimated_slip > base.estimated_slip, "slip parameter sensitivity");

    auto pmsm_profile = profile;
    pmsm_profile.motor.type = ptm::MotorType::Pmsm;
    ptm::ElectricalModel pmsm(pmsm_profile);
    const auto pmsm_state = pmsm.evaluate(point,0.0001);
    req(pmsm_state.estimated_torque_nm > 0.0 && pmsm_state.estimated_current_rms_a > 0.0, "PMSM torque/current");
    req(pmsm_state.estimated_slip == 0.0, "PMSM slip");
    req(std::abs(pmsm_state.estimated_torque_nm - 288.0) < 1e-9, "PMSM torque closed-form reference");
    req(std::abs(pmsm_state.estimated_current_rms_a - 120.0) < 1e-9, "PMSM current closed-form reference");
    req(std::abs(pmsm_state.stator_flux_wb - 0.9329523031752481) < 1e-9, "PMSM flux reference");
    const auto pmsm_low = pmsm.evaluate({10.0, 0.0, 0.2, ptm::OperatingMode::Motoring}, 0.0001);
    req(std::abs(pmsm_low.estimated_torque_nm - 229.1831180523293) < 1e-6,
        "PMSM lower-notch torque reference");
    req(std::abs(pmsm_low.estimated_current_rms_a - 95.49296585513719) < 1e-6,
        "PMSM lower-notch current reference");
    req(std::abs(pmsm_low.stator_flux_wb - 0.8865114237532229) < 1e-9,
        "PMSM lower-notch flux reference");
    req(std::isfinite(pmsm_state.stator_flux_wb), "PMSM flux");
    req(pmsm.evaluate({20,0,0.5,ptm::OperatingMode::ElectricBraking},0.0001).estimated_torque_nm < 0.0,
        "PMSM braking sign");

    const auto series = induction.simulate({10,2,0.5,ptm::OperatingMode::Motoring},1.0,0.1);
    req(series.size() == 11, "time series sample count");
    req(series.front().time_seconds == 0.0 && std::abs(series.back().time_seconds-1.0)<1e-12,
        "time series time range");
    req(series.back().state.electrical_frequency_hz > series.front().state.electrical_frequency_hz,
        "time series reflects acceleration");
    bool invalid_duration = false;
    try { (void)induction.simulate(point,-1.0,0.01); } catch (const std::invalid_argument&) { invalid_duration=true; }
    req(invalid_duration, "reject negative duration");
    bool excessive_series = false;
    try { (void)induction.simulate(point,100000.0,0.001); } catch (const std::length_error&) { excessive_series=true; }
    req(excessive_series, "reject excessive sample count");

    for (auto motor : {ptm::MotorType::Induction,ptm::MotorType::Pmsm}) {
        auto config = profile; config.motor.type = motor;
        ptm::ElectricalModel model(config);
        for (auto mode : {ptm::OperatingMode::Motoring,ptm::OperatingMode::Coast,ptm::OperatingMode::ElectricBraking})
            for (double speed : {0.0,1.0,20.0,50.0})
                for (double notch : {0.0,0.25,0.7,1.0}) {
                    const auto state = model.evaluate({speed,0.0,notch,mode},0.00317);
                    finite_state(state);
                    for (int value : state.phase_switch_state) req(value>=-1&&value<=1,"switch state bounds");
                }
    }

    std::array<int,5> switching_counts{};
    const std::array<ptm::PwmMode,5> pwm_modes{ptm::PwmMode::Sinusoidal,ptm::PwmMode::Asynchronous,
        ptm::PwmMode::Synchronous,ptm::PwmMode::Overmodulation,ptm::PwmMode::OnePulse};
    for (std::size_t index=0; index<pwm_modes.size(); ++index) {
        auto config=profile; config.inverter.pwm_mode=pwm_modes[index];
        const auto samples=ptm::ElectricalModel(config).simulate(point,0.05,1.0/20000.0);
        for (const auto& sample:samples) finite_state(sample.state);
        switching_counts[index]=transitions(samples,0);
    }
    req(switching_counts[1] > switching_counts[4], "asynchronous PWM has more transitions than one-pulse mode");
    req(switching_counts[2] > 0 && switching_counts[3] > 0, "synchronous and overmodulation switching activity");
    req(switching_counts[0] == 0, "sinusoidal averaged mode has no switching transitions");

    auto three_level=profile; three_level.inverter.levels=3;
    const auto three=ptm::ElectricalModel(three_level).evaluate(point,0.0001);
    for(int value:three.phase_switch_state) req(value>=-1&&value<=1,"three-level state bounds");

    auto invalid=profile; invalid.motor.rated_current_a=std::numeric_limits<double>::quiet_NaN();
    bool rejected=false; try{ptm::validate_profile(invalid);}catch(const std::invalid_argument&){rejected=true;}
    req(rejected,"reject non-finite profile parameter");
    bool bad_input=false; try{(void)induction.evaluate({20,0,1.2,ptm::OperatingMode::Motoring},0);}
    catch(const std::invalid_argument&){bad_input=true;}
    req(bad_input,"reject invalid notch");
    bool bad_time=false; try{(void)induction.evaluate(point,-1);}
    catch(const std::invalid_argument&){bad_time=true;}
    req(bad_time,"reject negative time");
    std::cout<<"All Phase 1 electrical model tests passed\n";
    return 0;
 } catch(const std::exception& error) {
    std::cerr<<"TEST FAILURE: "<<error.what()<<'\n';
    return 1;
 }
}
