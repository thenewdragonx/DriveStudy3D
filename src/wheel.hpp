#pragma once
#include "vehicle.hpp"
#include <array>
#include <cmath>
#include <algorithm>
#include <string>
namespace drive {
struct Axis { int index=-1; double low=-1, center=0, high=1; bool invert=false; };
struct WheelProfile { Axis steer{0}, gas{1,-1,0,1,true}, brake{2,-1,0,1,true}; double deadzone=.04, sensitivity=1; bool combined=false; };
struct WheelSample { std::array<double,32> axes{}; std::array<bool,32> valid{}; bool connected=false; };
inline bool validAxis(Axis a){
 return a.index>=0&&a.index<32&&std::isfinite(a.low)&&std::isfinite(a.center)&&std::isfinite(a.high)&&
        a.low>=-1&&a.high<=1&&a.center-a.low>=.001&&a.high-a.center>=.001;
}
inline bool validProfile(const WheelProfile& p){
 if(!validAxis(p.steer)||!validAxis(p.gas)||!validAxis(p.brake)||
    !std::isfinite(p.deadzone)||p.deadzone<0||p.deadzone>.5||
    !std::isfinite(p.sensitivity)||p.sensitivity<.2||p.sensitivity>5||
    p.steer.index==p.gas.index||p.steer.index==p.brake.index)return false;
 if(!p.combined)return p.gas.index!=p.brake.index;
 return p.gas.index==p.brake.index&&p.gas.invert!=p.brake.invert&&
        p.gas.low==p.brake.low&&p.gas.center==p.brake.center&&p.gas.high==p.brake.high;
}
inline bool axisReady(const WheelSample& s,Axis a){
 return validAxis(a)&&s.valid[std::size_t(a.index)]&&std::isfinite(s.axes[std::size_t(a.index)]);
}
inline bool wheelReady(const WheelSample& s,const WheelProfile& p){
 return s.connected&&validProfile(p)&&axisReady(s,p.steer)&&axisReady(s,p.gas)&&axisReady(s,p.brake);
}
inline double axisValue(const WheelSample& s, Axis a, bool pedal=false){
 if(!axisReady(s,a)) return 0;
 const double x=std::clamp(s.axes[a.index],a.low,a.high);
 if(pedal){double v=(x-a.low)/(a.high-a.low);return a.invert?1-v:v;}
 const double v=(x-a.center)/(x>=a.center?a.high-a.center:a.center-a.low);return a.invert?-v:v;
}
inline Input wheelInput(const WheelSample& s,const WheelProfile& p,int gear){
 Input u;u.gear=gear;
 if(!wheelReady(s,p)){u.brake=1;return u;}
 const double d=p.deadzone,v=axisValue(s,p.steer);
 u.steer=std::copysign(std::pow(std::max(0.,(std::abs(v)-d)/(1-d)),p.sensitivity),v);
 if(p.combined){
  u.throttle=std::max(0.,axisValue(s,p.gas));u.brake=std::max(0.,axisValue(s,p.brake));
  // Малый шум около нейтрального положения объединённой оси.
  auto filter=[](double a){return std::max(0.,(a-.02)/.98);};
  u.throttle=filter(u.throttle);u.brake=filter(u.brake);
 }else{u.throttle=axisValue(s,p.gas,true);u.brake=axisValue(s,p.brake,true);}
 if(u.brake>.05)u.throttle=0;
 return u;
}
// Независимое состояние разрешения газа. Нейтральные педали обязательны
// после подключения/потери фокуса; текущий шаг остаётся на тормозе.
class WheelGate {
 bool armed_=false;
public:
 void disarm(){armed_=false;}
 bool armed()const{return armed_;}
 Input apply(const WheelSample& s,const WheelProfile& p,int gear,bool active){
  auto u=wheelInput(s,p,gear);
  if(!active||!wheelReady(s,p))armed_=false;
  if(!armed_){
   if(active&&wheelReady(s,p)&&u.throttle<.02&&u.brake<.02)armed_=true;
   u.throttle=0;u.brake=1;if(!active)u.steer=0;
  }
  return u;
 }
};
class WheelDevice { public: virtual ~WheelDevice()=default; virtual WheelSample poll()=0; virtual std::string name() const{return {};} };
}
