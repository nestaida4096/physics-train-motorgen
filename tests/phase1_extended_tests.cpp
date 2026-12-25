#include "ptm/electrical_model.hpp"
#include "ptm/profile.hpp"
#include <array>
#include <cmath>
#include <complex>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>
static void check(bool ok,const char* m){if(!ok)throw std::runtime_error(m);}
static double dft(const std::vector<double>& x,double f,double fs){std::complex<double>s{};for(std::size_t n=0;n<x.size();++n){double a=-2*std::numbers::pi*f*static_cast<double>(n)/fs;s+=x[n]*std::complex<double>(std::cos(a),std::sin(a));}return 2*std::abs(s)/static_cast<double>(x.size());}
int main(){try{
const auto root=std::filesystem::path(PTM_SOURCE_DIR);const auto p=ptm::load_profile(root/"profiles/generic-induction.json");ptm::validate_profile(p);
const auto electrical_speed_for_hz=[&](double hz,double slip){return hz*2.0*std::numbers::pi*(1.0-slip)*p.wheel_diameter_m/(2.0*p.gear_ratio*static_cast<double>(p.motor.pole_pairs));};
ptm::ElectricalModel vf_model(p);
const auto vf_low=vf_model.evaluate({electrical_speed_for_hz(10.0,p.motor.rated_slip*0.8),0.0,0.8,ptm::OperatingMode::Motoring},0.0);
const auto vf_base=vf_model.evaluate({electrical_speed_for_hz(p.motor.rated_frequency_hz,p.motor.rated_slip*0.8),0.0,0.8,ptm::OperatingMode::Motoring},0.0);
const auto vf_high=vf_model.evaluate({electrical_speed_for_hz(100.0,p.motor.rated_slip*0.8),0.0,0.8,ptm::OperatingMode::Motoring},0.0);
check(std::abs(vf_low.stator_flux_wb-vf_base.stator_flux_wb)/vf_base.stator_flux_wb<0.02,"induction V/f should maintain flux below base frequency");
check(vf_high.stator_flux_wb<vf_base.stator_flux_wb*0.60,"induction field weakening should reduce flux above base frequency");

const auto tmp=std::filesystem::temp_directory_path()/"ptm-invalid-profile.json";
auto rejected=[&](const std::string& b){{std::ofstream f(tmp);f<<b;}bool bad=false;try{(void)ptm::load_profile(tmp);}catch(const std::exception&){bad=true;}std::filesystem::remove(tmp);return bad;};
check(rejected(R"({"name":"x","vehicle":{},"inverter":{},"motor":{}})"),"missing required fields");
check(rejected(R"({"name":7,"vehicle":{"wheel_diameter_m":0.8,"gear_ratio":6},"inverter":{"levels":2,"dc_link_voltage_v":1500,"carrier_frequency_hz":900,"pwm_mode":"asynchronous"},"motor":{"type":"induction","pole_pairs":2,"rated_power_w":100000,"rated_voltage_v":1000,"stator_resistance_ohm":0.1}})"),"wrong type");
check(rejected(R"({"name":"x","vehicle":{"wheel_diameter_m":0.8,"gear_ratio":6},"inverter":{"levels":2,"dc_link_voltage_v":1500,"carrier_frequency_hz":900,"pwm_mode":"invalid"},"motor":{"type":"induction","pole_pairs":2,"rated_power_w":100000,"rated_voltage_v":1000,"stator_resistance_ohm":0.1}})"),"unknown PWM");
check(rejected(R"({"name":"x","vehicle":{"wheel_diameter_m":0.8,"gear_ratio":6},"inverter":{"levels":2,"dc_link_voltage_v":1500,"carrier_frequency_hz":900,"pwm_mode":"asynchronous"},"motor":{"type":"unknown","pole_pairs":2,"rated_power_w":100000,"rated_voltage_v":1000,"stator_resistance_ohm":0.1}})"),"unknown motor");
std::size_t cases=0;
for(auto type:{ptm::MotorType::Induction,ptm::MotorType::Pmsm})for(double dc:{900.,1200.,1500.,1800.})for(double speed:{0.,2.,10.,25.,45.,70.})for(double notch:{0.,.1,.35,.7,1.}){auto c=p;c.motor.type=type;c.inverter.dc_link_voltage_v=dc;c.motor.stator_resistance_ohm*=1.+(cases%3)*.1;c.motor.rated_slip=.02+(cases%4)*.01;ptm::ElectricalModel m(c);for(auto mode:{ptm::OperatingMode::Motoring,ptm::OperatingMode::Coast,ptm::OperatingMode::ElectricBraking}){auto s=m.evaluate({speed,0,notch,mode},.0173);check(std::isfinite(s.electrical_frequency_hz)&&std::isfinite(s.fundamental_line_voltage_rms_v)&&std::isfinite(s.estimated_torque_nm)&&std::isfinite(s.estimated_current_rms_a)&&std::isfinite(s.stator_flux_wb),"sweep finite");check(s.electrical_frequency_hz>=0&&s.estimated_current_rms_a>=0,"sweep signs");++cases;}}
check(cases==720,"sweep count");
auto c=p;c.motor.type=ptm::MotorType::Pmsm;
const double coherent_speed=100.0*2.0*std::numbers::pi*c.wheel_diameter_m/(2.0*c.gear_ratio*static_cast<double>(c.motor.pole_pairs));
constexpr double fs=20000.0,dt=1.0/fs;
const std::array<ptm::PwmMode,5> modes{ptm::PwmMode::Sinusoidal,ptm::PwmMode::Asynchronous,ptm::PwmMode::Synchronous,ptm::PwmMode::Overmodulation,ptm::PwmMode::OnePulse};
std::array<double,5> fundamental_peaks{};
std::array<double,5> carrier_peaks{};
std::array<double,5> third_harmonics{};
std::array<double,5> fifth_harmonics{};
for(std::size_t i=0;i<modes.size();++i){
 c.inverter.pwm_mode=modes[i];ptm::ElectricalModel m(c);
 auto samples=m.simulate({coherent_speed,0,.8,ptm::OperatingMode::Motoring},.09995,dt);
 std::vector<double>x;x.reserve(samples.size());for(const auto&s:samples)x.push_back(s.state.phase_voltage_v[0]);
 fundamental_peaks[i]=dft(x,100.0,fs);
 carrier_peaks[i]=dft(x,900.0,fs);
 third_harmonics[i]=dft(x,300.0,fs);
 fifth_harmonics[i]=dft(x,500.0,fs);
}
check(std::abs(fundamental_peaks[0]-600.0)<1.0,"sinusoidal PWM fundamental reference");
check(fundamental_peaks[1]>540.0&&fundamental_peaks[1]<660.0,"asynchronous PWM fundamental tolerance");
check(fundamental_peaks[2]>540.0&&fundamental_peaks[2]<660.0,"synchronous PWM fundamental tolerance");
check(fundamental_peaks[3]>690.0&&fundamental_peaks[3]<735.0,"overmodulation fundamental tolerance");
check(std::abs(fundamental_peaks[4]-(2.0*c.inverter.dc_link_voltage_v/std::numbers::pi))<5.0,"one-pulse fundamental reference");
check(carrier_peaks[1]>1.0&&carrier_peaks[2]>1.0,"asynchronous/synchronous carrier spectral component");
check(std::abs(fifth_harmonics[4]/fundamental_peaks[4]-0.2)<0.01,"one-pulse fifth harmonic ratio");
std::cout<<"Extended tests passed; sweep_cases="<<cases<<" fundamental_peaks="<<fundamental_peaks[0]<<","<<fundamental_peaks[1]<<","<<fundamental_peaks[2]<<","<<fundamental_peaks[3]<<","<<fundamental_peaks[4]<<" async_carrier_peak="<<carrier_peaks[1]<<" onepulse_h3_ratio="<<third_harmonics[4]/fundamental_peaks[4]<<"\n";return 0;
}catch(const std::exception&e){std::cerr<<"EXTENDED TEST FAILURE: "<<e.what()<<"\n";return 1;}}
