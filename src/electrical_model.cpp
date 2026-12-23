#include "ptm/electrical_model.hpp"
#include "ptm/profile.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <numbers>
#include <stdexcept>
#include <utility>
namespace ptm { namespace {
using C=std::complex<double>;
double tri(double t,double f){double x=t*f-std::floor(t*f);return 1.0-4.0*std::abs(x-0.5);}
int state(double ref,double carrier,int levels){if(levels==2)return ref>=carrier?1:-1;if(ref>=0)return ref>=carrier?1:0;return ref<=-carrier?-1:0;}
}
ElectricalModel::ElectricalModel(VehicleProfile p):profile_(std::move(p)){validate_profile(profile_);}
ElectricalState ElectricalModel::evaluate(const OperatingPoint& in,double t) const {
 if(!std::isfinite(t)||t<0||!std::isfinite(in.vehicle_speed_mps)||!std::isfinite(in.acceleration_mps2)||!std::isfinite(in.notch)||in.notch<0||in.notch>1)throw std::invalid_argument("invalid operating point or time");
 const auto& m=profile_.motor; const double pp=static_cast<double>(m.pole_pairs);
 const double wm=std::abs(in.vehicle_speed_mps)*2.0/profile_.wheel_diameter_m*profile_.gear_ratio;
 const double demand=in.mode==OperatingMode::Coast?0.0:in.notch; const double direction=in.mode==OperatingMode::ElectricBraking?-1.0:1.0;
 const double mech_rpm=wm*60.0/(2.0*std::numbers::pi);
 const double rotor_electrical_hz=mech_rpm*pp/60.0;
 double slip=0.0; double fe=rotor_electrical_hz;
 if(m.type==MotorType::Induction && demand>0) { slip=std::clamp(m.rated_slip*demand,0.0005,0.25); fe=rotor_electrical_hz/(1.0-slip); }
 const double we=2.0*std::numbers::pi*fe, ws=we/pp;
 const double vdc=profile_.inverter.dc_link_voltage_v;
 const double vphase=std::min(m.rated_voltage_v/std::sqrt(3.0),vdc/(2.0*std::sqrt(2.0))*demand);
 double torque=0,current=0,id=0,iq=0,flux=0;
 if(demand>0 && fe>1e-5) {
  if(m.type==MotorType::Induction) {
   const double x1=we*m.stator_leakage_inductance_h, xm=we*m.magnetizing_inductance_h, x2=we*m.rotor_leakage_inductance_h;
   const C z1(m.stator_resistance_ohm,x1), zm(0,xm), zr(m.rotor_resistance_ohm/slip,x2);
   const C zth=z1*zm/(z1+zm); const C vth=vphase*zm/(z1+zm);
   const double rth=zth.real(), xth=zth.imag(), r2=m.rotor_resistance_ohm/slip;
   const double den=(rth+r2)*(rth+r2)+(xth+x2)*(xth+x2);
   torque=3.0*std::norm(vth)*r2/std::max(ws*den,1e-12);
   const C parallel=zm*zr/(zm+zr); const C ist=vphase/(z1+parallel);
   current=std::abs(ist); flux=std::abs(vphase/(we+1e-12))*std::sqrt(2.0);
  } else {
   // Steady-state surface/interior PMSM dq equations with voltage and current limiting.
   const double target=m.rated_power_w/std::max(2.0*std::numbers::pi*1500.0/60.0,1e-9)*demand;
   const double current_limit=m.rated_current_a;
   id=0.0; iq=direction*target/std::max(1.5*pp*m.magnet_flux_wb,1e-9);
   iq=std::clamp(iq,-current_limit,current_limit);
   const double vlimit=m.rated_voltage_v/std::sqrt(3.0);
   for(int k=0;k<8;k++){
    const double vd=m.stator_resistance_ohm*id-we*m.q_axis_inductance_h*iq;
    const double vq=m.stator_resistance_ohm*iq+we*(m.d_axis_inductance_h*id+m.magnet_flux_wb);
    const double vm=std::hypot(vd,vq);
    if(vm<=vlimit||vm<1e-9)break;
    const double scale=vlimit/vm; id*=scale; iq*=scale;
   }
   torque=1.5*pp*(m.magnet_flux_wb*iq+(m.d_axis_inductance_h-m.q_axis_inductance_h)*id*iq);
   current=std::hypot(id,iq); flux=std::hypot(m.magnet_flux_wb+m.d_axis_inductance_h*id,m.q_axis_inductance_h*iq);
  }
 }
 if(m.type==MotorType::Induction)torque*=direction;
 std::array<double,3> refs{}; const double angle=we*t;
 for(size_t i=0;i<3;i++){
  const double phase=angle+(i==0?0.0:(i==1?-2.0:2.0)*std::numbers::pi/3.0);
  double ref=demand*std::sin(phase);
  if(profile_.inverter.pwm_mode==PwmMode::Overmodulation) ref=std::clamp(demand*1.20*std::sin(phase),-1.0,1.0);
  if(profile_.inverter.pwm_mode==PwmMode::OnePulse) ref=demand*(std::sin(phase)>=0?1.0:-1.0);
  if(profile_.inverter.pwm_mode==PwmMode::Synchronous){const double ratio=std::max(1.0,std::round(profile_.inverter.carrier_frequency_hz/std::max(fe,1.0)));refs[i]=ref; (void)ratio;}
  else refs[i]=ref;
 }
 double carrier=tri(t,profile_.inverter.carrier_frequency_hz);
 if(profile_.inverter.pwm_mode==PwmMode::Sinusoidal||profile_.inverter.pwm_mode==PwmMode::OnePulse)carrier=0.0;
 if(profile_.inverter.pwm_mode==PwmMode::Synchronous){const double pulses=std::max(1.0,std::round(profile_.inverter.carrier_frequency_hz/std::max(fe,1.0)));carrier=tri(t,fe*pulses);}
 std::array<int,3> sw{};std::array<double,3> pole{};
 for(size_t i=0;i<3;i++){sw[i]=state(refs[i],carrier,profile_.inverter.levels);pole[i]=profile_.inverter.pwm_mode==PwmMode::Sinusoidal?refs[i]*vdc/2.0:static_cast<double>(sw[i])*vdc/2.0;}
 const double cm=(pole[0]+pole[1]+pole[2])/3.0;for(double& x:pole)x-=cm;
 ElectricalState out;out.electrical_frequency_hz=fe;out.fundamental_line_voltage_rms_v=std::sqrt(3.0)*vphase;out.synchronous_speed_rad_s=ws;out.estimated_torque_nm=torque;out.estimated_current_rms_a=current;out.estimated_slip=slip;out.d_axis_current_a=id;out.q_axis_current_a=iq;out.stator_flux_wb=flux;out.phase_voltage_v=pole;out.phase_switch_state=sw;return out;
}
}