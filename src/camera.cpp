#include "camera.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
namespace drive {
namespace {
constexpr double rad=std::numbers::pi/180.;
double finiteClamp(double v,double lo,double hi,double fallback){return std::isfinite(v)?std::clamp(v,lo,hi):fallback;}
Vec3 direction(double yaw,double pitch){
 return {std::sin(yaw)*std::cos(pitch),std::sin(pitch),std::cos(yaw)*std::cos(pitch)};
}
}
ViewSettings sanitize(ViewSettings s){
 s.eyeHeight=finiteClamp(s.eyeHeight,1.08,1.36,1.22);
 s.seatZ=finiteClamp(s.seatZ,.78,1.38,1.10);
 s.screenWidthCm=finiteClamp(s.screenWidthCm,25,200,60);
 s.distanceCm=finiteClamp(s.distanceCm,25,200,65);
 s.headYaw=finiteClamp(s.headYaw,-145,145,0);
 s.headPitch=finiteClamp(s.headPitch,-35,25,-3);
 for(unsigned i=0;i<3;++i){s.mirrorYaw[i]=finiteClamp(s.mirrorYaw[i],i==1?-25:0,i==1?25:45,i==1?0:18);s.mirrorPitch[i]=finiteClamp(s.mirrorPitch[i],-30,15,i==1?-2:-7);}
 return s;
}
double horizontalFov(double w,double d){
 w=finiteClamp(w,25,200,60);d=finiteClamp(d,25,200,65);
 return 2*std::atan(w/(2*d))/rad;
}
double verticalFov(double h,double aspect){
 h=finiteClamp(h,5,170,55);aspect=finiteClamp(aspect,.2,8,16./9.);
 return 2*std::atan(std::tan(h*rad/2)/aspect)/rad;
}
Vec3 localPoint(const State& s,double height,Vec3 p){
 return {s.x+std::cos(s.yaw)*p.x+std::sin(s.yaw)*p.z,height+p.y,s.z-std::sin(s.yaw)*p.x+std::cos(s.yaw)*p.z};
}
Camera driverCamera(const State& s,double height,ViewSettings v,double aspect){
 v=sanitize(v);
 return {localPoint(s,height,{-.35,v.eyeHeight,v.seatZ}),
 direction(s.yaw+v.headYaw*rad,v.headPitch*rad),verticalFov(horizontalFov(v.screenWidthCm,v.distanceCm),aspect),false};
}
Camera mirrorCamera(const State& s,double height,ViewSettings v,Mirror mirror,double aspect){
 v=sanitize(v);const unsigned i=static_cast<unsigned>(mirror);
 const double side=i==0?-1:i==2?1:0;
 // Боковые камеры у корпуса зеркала, центральная — у заднего стекла.
 // Приближение: виртуальная камера, а не геометрическое отражение в плоскости.
 Vec3 local=side==0?Vec3{0,1.26,-.94}:Vec3{side*1.04,1.08,1.82};
 const double outward=side==0?v.mirrorYaw[i]:-side*v.mirrorYaw[i];
 return {localPoint(s,height,local),direction(s.yaw+(180+outward)*rad,v.mirrorPitch[i]*rad),verticalFov(side==0?62:55,aspect),true};
}
Camera chaseCamera(const State& s,double height,double aspect){
 const auto eye=localPoint(s,height,{0,4,-7});
 return {eye,direction(s.yaw,-std::atan2(4.,10.)),verticalFov(90,aspect),false};
}
double wheelAngle(double steer){return finiteClamp(steer,-1,1,0)*270;}
std::array<Rect,3> mirrorLayout(int w,int h){
 if(w<320||h<200)return {};
 const int margin=std::max(4,w/100);
 const int sw=std::max(1,w*19/100),sh=std::max(1,std::min(h*21/100,sw*58/100));
 const int cw=w*26/100,ch=std::max(1,std::min(h*15/100,cw/3));
 return {{{margin,h*49/100,sw,sh},{(w-cw)/2,margin,cw,ch},{w-margin-sw,h*49/100,sw,sh}}};
}
}
