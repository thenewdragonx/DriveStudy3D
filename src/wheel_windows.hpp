#pragma once
#include "wheel.hpp"
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
namespace drive {
// WinMM: базовая совместимость с игровыми устройствами Windows.
class WindowsWheel final: public WheelDevice {
 UINT id; std::string deviceName;
public:
 explicit WindowsWheel(UINT i):id(i){}
 std::string name()const override{return deviceName;}
 WheelSample poll() override {
  WheelSample s; JOYCAPSW c{}; JOYINFOEX j{};j.dwSize=sizeof j;j.dwFlags=JOY_RETURNALL;
  if(joyGetDevCapsW(id,&c,sizeof c)!=JOYERR_NOERROR||joyGetPosEx(id,&j)!=JOYERR_NOERROR){deviceName.clear();return s;}
  char name[256]{};if(WideCharToMultiByte(CP_UTF8,0,c.szPname,-1,name,sizeof name,nullptr,nullptr)>0)deviceName=name;else deviceName.clear();
  s.connected=true;auto put=[&](int i,DWORD v,UINT lo,UINT hi,bool present){if(present&&hi>lo){s.valid[i]=true;s.axes[i]=std::clamp(2.*(double(v)-lo)/(hi-lo)-1.,-1.,1.);}};
  put(0,j.dwXpos,c.wXmin,c.wXmax,true);put(1,j.dwYpos,c.wYmin,c.wYmax,c.wNumAxes>=2);put(2,j.dwZpos,c.wZmin,c.wZmax,c.wCaps&JOYCAPS_HASZ);put(3,j.dwRpos,c.wRmin,c.wRmax,c.wCaps&JOYCAPS_HASR);put(4,j.dwUpos,c.wUmin,c.wUmax,c.wCaps&JOYCAPS_HASU);put(5,j.dwVpos,c.wVmin,c.wVmax,c.wCaps&JOYCAPS_HASV);return s;
 }
};
}
#endif
