#pragma once
#include "wheel.hpp"
#if defined(__linux__) && !defined(__ANDROID__)
#include <linux/joystick.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cerrno>
#include <string>
namespace drive {
// Интерфейс joydev: неблокирующее чтение, включая начальные события осей.
class LinuxWheel final: public WheelDevice {
 int fd=-1; WheelSample sample; std::string path,deviceName;
public:
 explicit LinuxWheel(std::string p):path(std::move(p)){}
 ~LinuxWheel(){if(fd>=0)close(fd);}
 std::string name() const override{return deviceName;}
 WheelSample poll() override {
  if(fd<0){
   fd=open(path.c_str(),O_RDONLY|O_NONBLOCK|O_CLOEXEC);sample={};deviceName.clear();
   if(fd<0)return sample;
   int version=0;unsigned char axes=0;
   if(ioctl(fd,JSIOCGVERSION,&version)<0||ioctl(fd,JSIOCGAXES,&axes)<0||!axes){close(fd);fd=-1;return sample;}
   char n[128]{};if(ioctl(fd,JSIOCGNAME(sizeof n),n)>=0){n[sizeof n-1]=0;deviceName=n;}
  }
  js_event e{};for(int i=0;i<256;++i){auto n=read(fd,&e,sizeof e);if(n==sizeof e){if((e.type&~JS_EVENT_INIT)==JS_EVENT_AXIS&&e.number<32){sample.axes[e.number]=std::clamp(e.value/32767.,-1.,1.);sample.valid[e.number]=true;}continue;}
   if(n<0&&errno==EINTR)continue;
   if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK))break;
   close(fd);fd=-1;sample={};deviceName.clear();return sample;}
  sample.connected=true;return sample;
 }
};
}
#endif
