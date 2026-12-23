#include "world.hpp"
#include <iostream>
#include <stdexcept>
using namespace drive;
void check(bool b,const char* n){if(!b)throw std::runtime_error(n);std::cout<<"PASS "<<n<<'\n';}
int main(){World w({{0,10,20,.15,.15}});Vehicle c;check(!w.collides(c.state()),"spawn");bool hit=false;for(int i=0;i<1200;++i)hit=w.step(c,{1})||hit;check(hit,"forward collision");check(c.state().z<6.5&&c.state().speed==0,"no penetration");for(int i=0;i<120;++i)w.step(c,{1,0,0,-1});check(c.state().speed<0,"escape reverse");World back({{0,-5,20,.1,.15}});c.reset();for(int i=0;i<1200;++i)back.step(c,{1,0,0,-1});check(c.state().z>-4.1&&c.state().speed==0,"reverse collision");World side({{2,0,.2,10,.15}});State s{};check(!side.collides(s),"side clearance");s.yaw=1.57079632679;check(side.collides(s),"rotated body");auto t=trainingWorld();check(t.elevation(55)==1&&t.elevation(65)==0,"ramp profile");s={};s.z=50;check(t.slope(s)>0,"uphill");s.z=60;check(t.slope(s)<0,"downhill");}
