#pragma once
namespace drive {
struct Parameters { double mass=1400, wheelbase=2.65, maxSteer=0.610865238, maxSpeed=50, reverseSpeed=8, traction=4000, brake=11000, rolling=0.012, drag=0.4, grip=0.7; };
struct Input { double throttle=0, brake=0, steer=0; int gear=1; bool handbrake=false; };
struct State { double x=0,z=0,yaw=0,speed=0,acceleration=0; };
class Vehicle {
 Parameters p_; State s_;
public:
 static constexpr double dt=1.0/120;
 explicit Vehicle(Parameters p={});
 const State& state() const {return s_;}
 void reset(){s_={};}
 void resetAt(double x,double z,double yaw=0){s_={x,z,yaw,0,0};}
 void stopAt(State s){s_=s;s_.acceleration=-s_.speed/dt;s_.speed=0;}
 void step(Input input, double slope=0);
};
}
