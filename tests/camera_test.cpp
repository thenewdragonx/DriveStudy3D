#include "camera.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>
using namespace drive;
int main(){
 int n=0;auto check=[&](bool ok,const char* name){if(!ok)throw std::runtime_error(name);++n;std::cout<<"PASS "<<name<<'\n';};
 auto near=[](double a,double b){return std::abs(a-b)<1e-8;};
 State s{};ViewSettings v;v.headPitch=0;
 auto c=driverCamera(s,0,v,16./9.);
 check(near(c.eye.x,-.35)&&near(c.eye.y,1.22)&&near(c.eye.z,1.10),"driver left seat");
 check(near(c.direction.z,1)&&near(c.direction.x,0),"forward");
 s.yaw=std::numbers::pi/2;c=driverCamera(s,.8,v,16./9.);
 check(near(c.eye.x,1.1)&&near(c.eye.y,2.02)&&near(c.eye.z,.35),"world position rotation/elevation");
 check(near(c.direction.x,1),"world heading");
 s={};v.headYaw=-90;c=driverCamera(s,0,v,1);
 check(near(c.direction.x,-1),"look left");
 v.headYaw=90;c=driverCamera(s,0,v,1);
 check(near(c.direction.x,1),"look right");
 v.headPitch=20;c=driverCamera(s,0,v,1);check(c.direction.y>0,"look up");
 check(near(horizontalFov(100,50),90),"monitor horizontal FOV");
 check(near(verticalFov(90,2),2*std::atan(.5)*180/std::numbers::pi),"vertical FOV");
 check(verticalFov(90,2)<verticalFov(90,1),"wide aspect");
 auto l=mirrorCamera(s,0,v,Mirror::Left,2),r=mirrorCamera(s,0,v,Mirror::Right,2),m=mirrorCamera(s,0,v,Mirror::Center,3);
 check(l.eye.x<-.9&&r.eye.x>.9&&m.eye.z<0,"mirror origins");
 check(l.direction.x<0&&r.direction.x>0&&m.direction.z<-.99,"mirror directions");
 check(l.direction.z<0&&r.direction.z<0&&l.reflected&&r.reflected&&m.reflected,"reflected views");
 v.mirrorYaw[0]=0;check(near(mirrorCamera(s,0,v,Mirror::Left,2).direction.x,0),"mirror angle setting");
 s.yaw=std::numbers::pi/2;check(mirrorCamera(s,0,v,Mirror::Center,2).direction.x<-.99,"mirror rotates with car");
 auto a=mirrorLayout(1920,1080);
 check(a[0].x+a[0].w<a[2].x&&a[1].y+a[1].h<a[0].y,"mirror layout separation");
 for(auto d:a)check(d.x>=0&&d.y>=0&&d.x+d.w<=1920&&d.y+d.h<=1080&&d.w>0&&d.h>0,"mirror rectangle bounds");
 check(mirrorLayout(100,100)[0].w==0,"small viewport");
 check(wheelAngle(-1)==-270&&wheelAngle(1)==270&&wheelAngle(0)==0,"wheel rotation");
 v.eyeHeight=99;v.mirrorPitch[0]=-99;v.headYaw=std::numeric_limits<double>::quiet_NaN();v=sanitize(v);
 check(v.eyeHeight==1.36&&v.headYaw==0&&v.mirrorPitch[0]==-30,"invalid settings");
 check(wheelAngle(std::numeric_limits<double>::quiet_NaN())==0,"invalid wheel input");
 check(!chaseCamera(s,0,1).reflected,"chase mode");
 std::cout<<n<<" checks passed\n";
}
