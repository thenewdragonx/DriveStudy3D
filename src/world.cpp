#include "world.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
namespace drive {
namespace { int cell(double x){return int(std::floor(x/8));} }
World::World(std::vector<Obstacle> objects,bool ramp):objects_(std::move(objects)),ramp_(ramp) {
 for(unsigned i=0;i<objects_.size();++i){auto o=objects_[i];
 if(!std::isfinite(o.x)||!std::isfinite(o.z)||!std::isfinite(o.width)||!std::isfinite(o.length)||!std::isfinite(o.height)||o.width<=0||o.length<=0||o.height<=0||std::abs(o.x)+o.width>10000||std::abs(o.z)+o.length>10000)throw std::invalid_argument("invalid obstacle");
 for(int x=cell(o.x-o.width/2);x<=cell(o.x+o.width/2);++x)for(int z=cell(o.z-o.length/2);z<=cell(o.z+o.length/2);++z)cells_[{x,z}].push_back(i);
 }
}
bool World::collides(const State& s) const {
 // SAT: четыре разделяющие оси для ориентированного кузова и прямоугольника.
 double fx=std::sin(s.yaw),fz=std::cos(s.yaw),rx=fz,rz=-fx;
 double cx=s.x+1.3*fx,cz=s.z+1.3*fz;
 for(int x=cell(cx-2.4);x<=cell(cx+2.4);++x)for(int z=cell(cz-2.4);z<=cell(cz+2.4);++z){auto it=cells_.find({x,z});if(it==cells_.end())continue;
 for(auto i:it->second){auto o=objects_[i];double dx=o.x-cx,dz=o.z-cz;bool separated=false;
 for(auto [ax,az]:{std::pair{1.,0.},std::pair{0.,1.},std::pair{fx,fz},std::pair{rx,rz}}){double a=2.2*std::abs(ax*fx+az*fz)+.9*std::abs(ax*rx+az*rz);double b=o.width/2*std::abs(ax)+o.length/2*std::abs(az);if(std::abs(dx*ax+dz*az)>a+b){separated=true;break;}}
 if(!separated)return true;
 }}return false;
}
double World::elevation(double z) const {return ramp_?.1*std::max(0.,std::min(z-45.,65.-z)):0.;}
double World::slope(const State& s) const {if(!ramp_)return 0.;double grade=s.z>45&&s.z<55?.1:s.z>=55&&s.z<65?-.1:0.;return std::atan(grade*std::cos(s.yaw));}
bool World::step(Vehicle& car,Input input) const {
 auto old=car.state();car.step(input,slope(old));auto next=car.state();
 // Проверяем промежуточные положения, включая вращение кузова.
 double angle=std::remainder(next.yaw-old.yaw,6.283185307179586);int n=std::max(1,int(std::ceil((std::hypot(next.x-old.x,next.z-old.z)+3.6*std::abs(angle))/.025)));
 for(int i=1;i<=n;++i){double t=double(i)/n;State s=old;s.x+=(next.x-old.x)*t;s.z+=(next.z-old.z)*t;s.yaw+=angle*t;if(collides(s)){car.stopAt(old);return true;}}
 return false;
}
World trainingWorld(){std::vector<Obstacle> o{{-10,0,.2,180,.15},{10,0,.2,180,.15},{0,89,20,.3,.15},{0,-89,20,.3,.15},{7,12,1.8,4.4,1.5},{7,24,1.8,4.4,1.5}};for(int z=30;z<=40;z+=5)o.push_back({7.,double(z),.4,.4,1});return World(std::move(o));}
}
