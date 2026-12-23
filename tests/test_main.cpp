#include "ptm/electrical_model.hpp"
#include "ptm/profile.hpp"
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

static void req(bool v, const char* m) { if (!v) throw std::runtime_error(m); }
static void finite_state(const ptm::ElectricalState& s) {
    req(std::isfinite(s.electrical_frequency_hz), "finite electrical frequency");
    req(std::isfinite(s.fundamental_line_voltage_rms_v), "finite voltage");
    req(std::isfinite(s.synchronous_speed_rad_s), "finite synchronous speed");
    req(std::isfinite(s.estimated_torque_nm), "finite torque");
    req(std::isfinite(s.estimated_current_rms_a), "finite current");
    req(std::isfinite(s.stator_flux_wb), "finite flux");
    for (double v : s.phase_voltage_v) req(std::isfinite(v), "finite phase voltage");
}
int main() {
 try {
  ptm::VehicleProfile p;
  ptm::validate_profile(p);
  ptm::ElectricalModel im(p);
  auto a=im.evaluate({20,0,0.5,ptm::OperatingMode::Motoring},0.0001);
  req(a.electrical_frequency_hz>0,"IM frequency");
  req(a.estimated_current_rms_a>0,"IM current");
  req(a.estimated_torque_nm>0,"IM torque");
  req(a.estimated_slip>0&&a.estimated_slip<1,"IM slip");
  auto b=im.evaluate({20,0,0.5,ptm::OperatingMode::ElectricBraking},0.0001);
  req(b.estimated_torque_nm<0,"IM braking sign");
  auto c=im.evaluate({20,0,0,ptm::OperatingMode::Coast},0.0001);
  req(c.estimated_torque_nm==0&&c.estimated_current_rms_a==0,"coast");
  auto stopped=im.evaluate({0,0,0.5,ptm::OperatingMode::Motoring},0.0001);
  req(stopped.electrical_frequency_hz==0,"zero-speed electrical frequency");
  req(stopped.estimated_torque_nm==0,"zero-speed model boundary");
  auto highSlip=p; highSlip.motor.rated_slip=0.08;
  ptm::ElectricalModel imHigh(highSlip);
  auto hs=imHigh.evaluate({20,0,0.5,ptm::OperatingMode::Motoring},0.0001);
  req(hs.estimated_slip>a.estimated_slip,"slip parameter sensitivity");
  p.motor.type=ptm::MotorType::Pmsm;
  ptm::ElectricalModel pm(p);
  auto d=pm.evaluate({20,0,0.5,ptm::OperatingMode::Motoring},0.0001);
  req(d.estimated_torque_nm>0&&d.estimated_current_rms_a>0,"PMSM torque/current");
  req(d.estimated_slip==0,"PMSM slip");
  req(std::isfinite(d.stator_flux_wb),"PMSM flux");
  auto db=pm.evaluate({20,0,0.5,ptm::OperatingMode::ElectricBraking},0.0001);
  req(db.estimated_torque_nm<0,"PMSM braking sign");

  for (auto motor : {ptm::MotorType::Induction,ptm::MotorType::Pmsm}) {
   auto q=p; q.motor.type=motor;
   for (auto mode : {ptm::OperatingMode::Motoring,ptm::OperatingMode::Coast,ptm::OperatingMode::ElectricBraking}) {
    ptm::ElectricalModel model(q);
    for (double speed : {0.0,1.0,20.0,50.0}) for (double notch : {0.0,0.25,0.7,1.0}) {
     auto s=model.evaluate({speed,0.0,notch,mode},0.00317);
     finite_state(s);
     for (int x:s.phase_switch_state) req(x>=-1&&x<=1,"switch state bounds");
    }
   }
  }

  std::array<double,3> sine{},pulse{};
  for (auto mode : {ptm::PwmMode::Sinusoidal,ptm::PwmMode::Asynchronous,ptm::PwmMode::Synchronous,ptm::PwmMode::Overmodulation,ptm::PwmMode::OnePulse}) {
   auto q=p; q.inverter.pwm_mode=mode;
   ptm::ElectricalModel pwm(q);
   auto s=pwm.evaluate({20,0,0.7,ptm::OperatingMode::Motoring},0.000137);
   finite_state(s);
   for (int x:s.phase_switch_state) req(x>=-1&&x<=1,"PWM state bounds");
   if(mode==ptm::PwmMode::Sinusoidal)sine=s.phase_voltage_v;
   if(mode==ptm::PwmMode::OnePulse)pulse=s.phase_voltage_v;
  }
  req(std::abs(sine[0]-pulse[0])+std::abs(sine[1]-pulse[1])+std::abs(sine[2]-pulse[2])>1e-6,"sinusoidal vs one-pulse distinction");
  auto three=p; three.inverter.levels=3; ptm::ElectricalModel npc(three);
  auto n=npc.evaluate({20,0,0.7,ptm::OperatingMode::Motoring},0.0001);
  for(int x:n.phase_switch_state)req(x>=-1&&x<=1,"three-level state bounds");

  auto invalid=p; invalid.motor.rated_current_a=std::numeric_limits<double>::quiet_NaN();
  bool badProfile=false; try{ptm::validate_profile(invalid);}catch(const std::invalid_argument&){badProfile=true;}
  req(badProfile,"reject non-finite profile parameter");
  bool badInput=false; try{im.evaluate({20,0,1.2,ptm::OperatingMode::Motoring},0);}catch(const std::invalid_argument&){badInput=true;}
  req(badInput,"reject invalid notch");
  bool badTime=false; try{im.evaluate({20,0,0.5,ptm::OperatingMode::Motoring},-1);}catch(const std::invalid_argument&){badTime=true;}
  req(badTime,"reject negative time");

  std::cout<<"All Phase 1 electrical model tests passed\n";
  return 0;
 } catch(const std::exception& e) { std::cerr<<"TEST FAILURE: "<<e.what()<<'\n'; return 1; }
}
