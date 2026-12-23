#include "vehicle.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <numbers>
namespace drive {
Vehicle::Vehicle(Parameters p):p_(p){
 for(double v:{p.mass,p.wheelbase,p.maxSteer,p.maxSpeed,p.reverseSpeed,p.traction,p.brake,p.rolling,p.drag,p.grip}) if(!std::isfinite(v)||v<0) throw std::invalid_argument("invalid parameters");
 if(p.mass<=0||p.wheelbase<=0||p.maxSteer>=std::numbers::pi/2||p.grip<=0) throw std::invalid_argument("invalid vehicle geometry");
}
void Vehicle::step(Input u,double slope){
 auto clean=[](double x,double lo,double hi){return std::isfinite(x)?std::clamp(x,lo,hi):0.;};
 u.throttle=clean(u.throttle,0,1);u.brake=clean(u.brake,0,1);u.steer=clean(u.steer,-1,1); slope=clean(slope,-0.5,0.5);
 const double v=s_.speed,g=9.81, normal=p_.mass*g*std::cos(slope), limit=p_.grip*normal;
 int gear=(u.gear>0)-(u.gear<0);
 double drive=gear*u.throttle*p_.traction;
 if(v*gear<0 && std::abs(v)>0.2) drive=0;
 double braking=std::max(u.brake,u.handbrake?1.:0.)*p_.brake;
 if(braking>0) drive=0;
 double force=std::clamp(drive,-limit,limit)-p_.mass*g*std::sin(slope)-p_.drag*v*std::abs(v);
 double resist=p_.rolling*normal+std::min(braking,limit);
 double next;
 if(std::abs(v)<1e-9) next=std::copysign(std::max(0.,std::abs(force)-resist),force)/p_.mass*dt;
 else {next=v+(force-std::copysign(resist,v))/p_.mass*dt; if(next*v<0) next=0;}
 next=std::clamp(next,-p_.reverseSpeed,p_.maxSpeed);
 double mean=(v+next)*0.5, curvature=std::tan(u.steer*p_.maxSteer)/p_.wheelbase;
 if(std::abs(mean)>0.01) {double kmax=p_.grip*g/(mean*mean);curvature=std::clamp(curvature,-kmax,kmax);}
 double angle=mean*curvature*dt, mid=s_.yaw+angle/2;
 s_.x+=mean*dt*std::sin(mid);s_.z+=mean*dt*std::cos(mid);
 s_.yaw=std::remainder(s_.yaw+angle,2*std::numbers::pi);s_.acceleration=(next-v)/dt;s_.speed=next;
}
}
