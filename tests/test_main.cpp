#include "ptm/electrical_model.hpp"
#include "ptm/profile.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
static void req(bool v,const char*m){if(!v)throw std::runtime_error(m);}
int main(){try{
 ptm::VehicleProfile p;ptm::validate_profile(p);ptm::ElectricalModel im(p);
 auto a=im.evaluate({20,0,0.5,ptm::OperatingMode::Motoring},0.0001);
 req(a.electrical_frequency_hz>0,"IM frequency");req(a.estimated_current_rms_a>0,"IM current");req(a.estimated_torque_nm>0,"IM torque");req(a.estimated_slip>0&&a.estimated_slip<1,"IM slip");
 auto b=im.evaluate({20,0,0.5,ptm::OperatingMode::ElectricBraking},0.0001);req(b.estimated_torque_nm<0,"IM braking sign");
 auto c=im.evaluate({20,0,0,ptm::OperatingMode::Coast},0.0001);req(c.estimated_torque_nm==0&&c.estimated_current_rms_a==0,"coast");
 auto highSlip=p;highSlip.motor.rated_slip=0.08;ptm::ElectricalModel imHigh(highSlip);auto hs=imHigh.evaluate({20,0,0.5,ptm::OperatingMode::Motoring},0.0001);req(hs.estimated_slip>a.estimated_slip,"slip parameter affects operating point");
 p.motor.type=ptm::MotorType::Pmsm;ptm::ElectricalModel pm(p);auto d=pm.evaluate({20,0,0.5,ptm::OperatingMode::Motoring},0.0001);
 req(d.estimated_torque_nm>0&&d.estimated_current_rms_a>0,"PMSM torque/current");req(d.estimated_slip==0,"PMSM slip");req(std::isfinite(d.stator_flux_wb),"PMSM flux");
 std::array<double,3> sine{},pulse{};
 for(auto mode:{ptm::PwmMode::Sinusoidal,ptm::PwmMode::Asynchronous,ptm::PwmMode::Synchronous,ptm::PwmMode::Overmodulation,ptm::PwmMode::OnePulse}){p.inverter.pwm_mode=mode;ptm::ElectricalModel pwm(p);auto s=pwm.evaluate({20,0,0.7,ptm::OperatingMode::Motoring},0.000137);for(int x:s.phase_switch_state)req(x>=-1&&x<=1,"PWM state bounds");if(mode==ptm::PwmMode::Sinusoidal)sine=s.phase_voltage_v;if(mode==ptm::PwmMode::OnePulse)pulse=s.phase_voltage_v;}
 req(std::abs(sine[0]-pulse[0])+std::abs(sine[1]-pulse[1])+std::abs(sine[2]-pulse[2])>1e-6,"sinusoidal and one-pulse outputs differ");
 p.inverter.levels=3;ptm::ElectricalModel npc(p);auto n=npc.evaluate({20,0,0.7,ptm::OperatingMode::Motoring},0.0001);for(int x:n.phase_switch_state)req(x>=-1&&x<=1,"NPC states");
 bool bad=false;try{im.evaluate({20,0,1.2,ptm::OperatingMode::Motoring},0);}catch(const std::invalid_argument&){bad=true;}req(bad,"reject notch");
 std::cout<<"All Phase 1 electrical model tests passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<"TEST FAILURE: "<<e.what()<<'\n';return 1;}}