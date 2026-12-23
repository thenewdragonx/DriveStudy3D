#pragma once
#include "vehicle.hpp"
#include <array>
namespace drive {
struct Vec3 { double x=0,y=0,z=0; };
struct Camera { Vec3 eye,direction; double verticalFov=55; bool reflected=false; };
enum class Mirror { Left, Center, Right };
struct ViewSettings {
 double eyeHeight=1.22, seatZ=1.10;
 double screenWidthCm=60, distanceCm=65;
 double headYaw=0, headPitch=-3;
 bool mirrors=true;
 std::array<double,3> mirrorYaw{18,0,18}, mirrorPitch{-7,-2,-7};
};
ViewSettings sanitize(ViewSettings settings);
double horizontalFov(double screenWidthCm,double distanceCm);
double verticalFov(double horizontalDeg,double aspect);
Vec3 localPoint(const State& state,double elevation,Vec3 local);
Camera driverCamera(const State& state,double elevation,ViewSettings settings,double aspect);
Camera mirrorCamera(const State& state,double elevation,ViewSettings settings,Mirror mirror,double aspect);
Camera chaseCamera(const State& state,double elevation,double aspect);
double wheelAngle(double normalizedSteer);
struct Rect { int x=0,y=0,w=0,h=0; }; // top-left, device pixels
std::array<Rect,3> mirrorLayout(int width,int height);
}
