#include "wheel.hpp"
#include "wheel_linux.hpp"
#include <iostream>
int main(){using namespace drive; WheelProfile p;WheelSample s;int n=0;auto check=[&](bool b){++n;if(!b){std::cerr<<"FAIL "<<n<<'\n';std::exit(1);}};check(wheelInput(s,p,1).brake==1);s.connected=true;s.valid[0]=s.valid[1]=s.valid[2]=true;s.axes[1]=s.axes[2]=1;check(wheelInput(s,p,1).brake==0);check(wheelInput(s,p,1).throttle==0);s.axes[1]=-1;check(wheelInput(s,p,1).throttle==1);s.axes[2]=-1;check(wheelInput(s,p,1).throttle==0);check(wheelInput(s,p,-1).gear==-1);s.axes[0]=.02;check(wheelInput(s,p,1).steer==0);s.axes[0]=1;check(wheelInput(s,p,1).steer==1);s.valid[0]=false;check(wheelInput(s,p,1).brake==1);p.steer.index=99;check(wheelInput(s,p,1).brake==1);
#if defined(__linux__) && !defined(__ANDROID__)
 LinuxWheel missing("/nonexistent/drive-wheel");check(!missing.poll().connected);
#endif
 // Профили и безопасное повторное включение.
 p=WheelProfile{};s={};s.connected=true;s.valid[0]=s.valid[1]=s.valid[2]=true;s.axes[1]=s.axes[2]=1;
 check(validProfile(p));check(wheelReady(s,p));p.gas.index=p.steer.index;check(!validProfile(p));check(wheelInput(s,p,1).brake==1);
 p=WheelProfile{};p.deadzone=std::nan("");check(!validProfile(p));p=WheelProfile{};p.steer.center=p.steer.high;check(!validProfile(p));
 p=WheelProfile{};s.axes[0]=std::nan("");check(!wheelReady(s,p));check(wheelInput(s,p,1).brake==1);s.axes[0]=0;
 WheelGate gate;s.axes[1]=-1;check(gate.apply(s,p,1,true).brake==1&&!gate.armed());
 s.axes[1]=1;check(gate.apply(s,p,1,true).brake==1&&gate.armed());
 s.axes[1]=-1;check(gate.apply(s,p,1,true).throttle==1);
 s.connected=false;check(gate.apply(s,p,1,true).brake==1&&!gate.armed());
 s.connected=true;check(gate.apply(s,p,1,true).throttle==0&&!gate.armed());
 s.axes[1]=1;gate.apply(s,p,1,true);check(gate.armed());
 check(gate.apply(s,p,1,false).brake==1&&!gate.armed());
 p.combined=true;p.brake=p.gas;p.brake.invert=!p.gas.invert;check(validProfile(p));
 s.axes[1]=0;check(wheelReady(s,p)&&wheelInput(s,p,1).brake==0&&wheelInput(s,p,1).throttle==0);
 s.axes[1]=-1;check(wheelInput(s,p,1).throttle==1&&wheelInput(s,p,1).brake==0);
 s.axes[1]=1;check(wheelInput(s,p,1).brake==1&&wheelInput(s,p,1).throttle==0);
 s.axes[1]=.01;check(wheelInput(s,p,1).brake==0);p.brake.invert=p.gas.invert;check(!validProfile(p));
 p.brake.invert=!p.gas.invert;p.brake.center=.1;check(!validProfile(p));
 p=WheelProfile{};p.brake.index=32;check(!wheelReady(s,p));
 std::cout<<n<<" checks passed\n";}
