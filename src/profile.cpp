#include "ptm/profile.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <stdexcept>
#include <cmath>
namespace ptm { using json=nlohmann::json;
void validate_profile(const VehicleProfile&p){
 if(p.name.empty())throw std::invalid_argument("profile.name must not be empty");
 if(!(p.wheel_diameter_m>0)||!std::isfinite(p.wheel_diameter_m))throw std::invalid_argument("wheel_diameter_m must be finite and positive");
 if(!(p.gear_ratio>0)||!std::isfinite(p.gear_ratio))throw std::invalid_argument("gear_ratio must be finite and positive");
 if(p.inverter.levels!=2&&p.inverter.levels!=3)throw std::invalid_argument("inverter.levels must be 2 or 3");
 if(!(p.inverter.dc_link_voltage_v>0)||!std::isfinite(p.inverter.dc_link_voltage_v)||!(p.inverter.carrier_frequency_hz>0)||!std::isfinite(p.inverter.carrier_frequency_hz))throw std::invalid_argument("inverter voltage/frequency must be finite and positive");
 if(p.motor.pole_pairs<=0||!(p.motor.rated_power_w>0)||!(p.motor.rated_voltage_v>0)||!(p.motor.rated_current_a>0))throw std::invalid_argument("motor ratings and pole pairs must be positive");
 const double a[]={p.motor.stator_resistance_ohm,p.motor.rotor_resistance_ohm,p.motor.stator_leakage_inductance_h,p.motor.rotor_leakage_inductance_h,p.motor.magnetizing_inductance_h,p.motor.d_axis_inductance_h,p.motor.q_axis_inductance_h,p.motor.magnet_flux_wb};
 for(double x:a)if(!(x>0)||!std::isfinite(x))throw std::invalid_argument("motor electrical parameters must be finite and positive");
 if(!(p.motor.rated_slip>0&&p.motor.rated_slip<1))throw std::invalid_argument("motor.rated_slip must be between 0 and 1");
}
VehicleProfile load_profile(const std::filesystem::path&path){
 std::ifstream s(path);if(!s)throw std::runtime_error("cannot open profile: "+path.string());auto j=json::parse(s);VehicleProfile p;
 p.name=j.at("name").get<std::string>();p.wheel_diameter_m=j.at("vehicle").at("wheel_diameter_m").get<double>();p.gear_ratio=j.at("vehicle").at("gear_ratio").get<double>();
 const auto&i=j.at("inverter");p.inverter.levels=i.at("levels").get<int>();p.inverter.dc_link_voltage_v=i.at("dc_link_voltage_v").get<double>();p.inverter.carrier_frequency_hz=i.at("carrier_frequency_hz").get<double>();
 const auto pwm=i.at("pwm_mode").get<std::string>();if(pwm=="sinusoidal")p.inverter.pwm_mode=PwmMode::Sinusoidal;else if(pwm=="asynchronous")p.inverter.pwm_mode=PwmMode::Asynchronous;else if(pwm=="synchronous")p.inverter.pwm_mode=PwmMode::Synchronous;else if(pwm=="overmodulation")p.inverter.pwm_mode=PwmMode::Overmodulation;else if(pwm=="one_pulse")p.inverter.pwm_mode=PwmMode::OnePulse;else throw std::invalid_argument("unsupported inverter.pwm_mode: "+pwm);
 const auto&m=j.at("motor");const auto type=m.at("type").get<std::string>();if(type=="induction")p.motor.type=MotorType::Induction;else if(type=="pmsm")p.motor.type=MotorType::Pmsm;else throw std::invalid_argument("unsupported motor.type: "+type);
 p.motor.pole_pairs=m.at("pole_pairs").get<int>();p.motor.rated_power_w=m.at("rated_power_w").get<double>();p.motor.rated_voltage_v=m.at("rated_voltage_v").get<double>();p.motor.stator_resistance_ohm=m.at("stator_resistance_ohm").get<double>();
 p.motor.rotor_resistance_ohm=m.value("rotor_resistance_ohm",p.motor.rotor_resistance_ohm);p.motor.stator_leakage_inductance_h=m.value("stator_leakage_inductance_h",p.motor.stator_leakage_inductance_h);p.motor.rotor_leakage_inductance_h=m.value("rotor_leakage_inductance_h",p.motor.rotor_leakage_inductance_h);p.motor.magnetizing_inductance_h=m.value("magnetizing_inductance_h",p.motor.magnetizing_inductance_h);p.motor.d_axis_inductance_h=m.value("d_axis_inductance_h",p.motor.d_axis_inductance_h);p.motor.q_axis_inductance_h=m.value("q_axis_inductance_h",p.motor.q_axis_inductance_h);p.motor.magnet_flux_wb=m.value("magnet_flux_wb",p.motor.magnet_flux_wb);p.motor.rated_slip=m.value("rated_slip",p.motor.rated_slip);p.motor.rated_current_a=m.value("rated_current_a",p.motor.rated_current_a);validate_profile(p);return p;
}}
