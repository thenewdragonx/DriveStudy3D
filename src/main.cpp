#include "vehicle.hpp"
#include <iostream>
int main(){drive::Vehicle car;for(int i=0;i<2400;++i){drive::Input u;u.throttle=i<1200?1:0;u.brake=i>=1800?1:0;car.step(u);if(i%120==119)std::cout<<(i+1)/120<<" s: "<<car.state().speed*3.6<<" km/h, "<<car.state().z<<" m\n";}}
