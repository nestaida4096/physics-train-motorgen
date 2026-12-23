#include "ptm/electrical_model.hpp"
#include "ptm/profile.hpp"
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
const auto tmp=std::filesystem::temp_directory_path()/"ptm-invalid-profile.json";
auto rejected=[&](const std::string& b){{std::ofstream f(tmp);f<<b;}bool bad=false;try{(void)ptm::load_profile(tmp);}catch(const std::exception&){bad=true;}std::filesystem::remove(tmp);return bad;};
check(rejected(R"({"name":"x","vehicle":{},"inverter":{},"motor":{}})"),"missing required fields");
check(rejected(R"({"name":7,"vehicle":{"wheel_diameter_m":0.8,"gear_ratio":6},"inverter":{"levels":2,"dc_link_voltage_v":1500,"carrier_frequency_hz":900,"pwm_mode":"asynchronous"},"motor":{"type":"induction","pole_pairs":2,"rated_power_w":100000,"rated_voltage_v":1000,"stator_resistance_ohm":0.1}})"),"wrong type");
check(rejected(R"({"name":"x","vehicle":{"wheel_diameter_m":0.8,"gear_ratio":6},"inverter":{"levels":2,"dc_link_voltage_v":1500,"carrier_frequency_hz":900,"pwm_mode":"invalid"},"motor":{"type":"induction","pole_pairs":2,"rated_power_w":100000,"rated_voltage_v":1000,"stator_resistance_ohm":0.1}})"),"unknown PWM");
check(rejected(R"({"name":"x","vehicle":{"wheel_diameter_m":0.8,"gear_ratio":6},"inverter":{"levels":2,"dc_link_voltage_v":1500,"carrier_frequency_hz":900,"pwm_mode":"asynchronous"},"motor":{"type":"unknown","pole_pairs":2,"rated_power_w":100000,"rated_voltage_v":1000,"stator_resistance_ohm":0.1}})"),"unknown motor");
std::size_t cases=0;
for(auto type:{ptm::MotorType::Induction,ptm::MotorType::Pmsm})for(double dc:{900.,1200.,1500.,1800.})for(double speed:{0.,2.,10.,25.,45.,70.})for(double notch:{0.,.1,.35,.7,1.}){auto c=p;c.motor.type=type;c.inverter.dc_link_voltage_v=dc;c.motor.stator_resistance_ohm*=1.+(cases%3)*.1;c.motor.rated_slip=.02+(cases%4)*.01;ptm::ElectricalModel m(c);for(auto mode:{ptm::OperatingMode::Motoring,ptm::OperatingMode::Coast,ptm::OperatingMode::ElectricBraking}){auto s=m.evaluate({speed,0,notch,mode},.0173);check(std::isfinite(s.electrical_frequency_hz)&&std::isfinite(s.fundamental_line_voltage_rms_v)&&std::isfinite(s.estimated_torque_nm)&&std::isfinite(s.estimated_current_rms_a)&&std::isfinite(s.stator_flux_wb),"sweep finite");check(s.electrical_frequency_hz>=0&&s.estimated_current_rms_a>=0,"sweep signs");++cases;}}
check(cases==720,"sweep count");
auto c=p;c.inverter.pwm_mode=ptm::PwmMode::Asynchronous;ptm::ElectricalModel m(c);constexpr double fs=20000,dt=1/fs;auto samples=m.simulate({20,0,.8,ptm::OperatingMode::Motoring},.1,dt);std::vector<double>x;for(auto&s:samples)x.push_back(s.state.phase_voltage_v[0]);double f=samples.front().state.electrical_frequency_hz;double fundamental=dft(x,f,fs),carrier=dft(x,c.inverter.carrier_frequency_hz,fs);check(fundamental>50&&fundamental<c.inverter.dc_link_voltage_v,"fundamental bound");check(carrier>1,"carrier component");
std::cout<<"Extended tests passed; sweep_cases="<<cases<<" fundamental_peak_v="<<fundamental<<" carrier_peak_v="<<carrier<<"\n";return 0;
}catch(const std::exception&e){std::cerr<<"EXTENDED TEST FAILURE: "<<e.what()<<"\n";return 1;}}
