#include "ambient.hpp"
#include "traffic.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <iomanip>
#include <iostream>
using namespace drive;
int main(){
 constexpr int ticks=180*120;
 const auto world=traffic::cityWorld();
 std::array<double,7> samples{};
 double checksum=0;
 for(auto& sample:samples){
  Vehicle player;player.resetAt(1.75,-85);
  ambient::Traffic t(batch::Mode::Cpu);
  const auto begin=std::chrono::steady_clock::now();
  for(int i=0;i<ticks;++i){
   Input in{};if(i>=150*120)in.throttle=1.;
   t.step(world,player,in,i*Vehicle::dt);
  }
  sample=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count()/ticks;
  checksum+=player.state().z+t.actors()[0].z;
 }
 std::sort(samples.begin(),samples.end());
 std::cout<<std::fixed<<std::setprecision(3)
          <<"ticks_per_run,median_us_tick,min_us_tick,max_us_tick,checksum\n"
          <<ticks<<','<<samples[3]<<','<<samples.front()<<','<<samples.back()<<','<<checksum<<'\n';
}
