#include "vehicle.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace drive;
void check(bool b,const char* name){if(!b)throw std::runtime_error(name);std::cout<<"PASS "<<name<<'\n';}
int main(){Vehicle c;for(int i=0;i<120;i++)c.step({});check(c.state().speed==0,"rest");for(int i=0;i<1200;i++)c.step({1});check(c.state().speed>20,"acceleration");auto v=c.state().speed;for(int i=0;i<120;i++)c.step({});check(c.state().speed>0&&c.state().speed<v,"coasting");for(int i=0;i<1200;i++)c.step({0,1});check(c.state().speed==0,"brake without reversal");c.reset();for(int i=0;i<240;i++)c.step({1,0,0,-1});check(c.state().z<0,"reverse");c.reset();for(int i=0;i<240;i++)c.step({1,0,0.5});check(c.state().x>0&&c.state().yaw>0,"turn");c.reset();for(int i=0;i<120;i++)c.step({1,0,0,1,true});check(c.state().speed==0,"handbrake");c.step({std::numeric_limits<double>::quiet_NaN()});check(std::isfinite(c.state().speed),"invalid input");Vehicle heavy(Parameters{.mass=2800});c.reset();for(int i=0;i<120;i++){c.step({1});heavy.step({1});}check(c.state().speed>heavy.state().speed,"mass");c.reset();for(int i=0;i<120;i++)c.step({},0.1);check(c.state().speed<0,"hill rollback");}
