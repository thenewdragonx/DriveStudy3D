#include "ambient.hpp"
#include "traffic.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
namespace drive::ambient {
namespace {
constexpr double pi=std::numbers::pi, dt=Vehicle::dt;
constexpr double carHalf=2.2, margin=.25;
struct Route { double x,z,yaw,end; bool main; };
constexpr Route routes[]={{1.75,-65,0,96,true},{-1.75,90,pi,96,true},
 {-30,-1.75,pi/2,30,false},{30,1.75,-pi/2,30,false},
 {0,0,0,0,false},{-30,52.25,pi/2,30,false},
 {30,traffic::equalJunctionZ+1.75,-pi/2,30,false}};
double along(const batch::Box& a){return a.x*a.fx+a.z*a.fz;}
double coordinate(double x,double z,const batch::Box& a){return x*a.fx+z*a.fz;}
double gap(const batch::Box& a,const batch::Box& b){
 const double dx=b.x-a.x,dz=b.z-a.z,fx=a.fx,fz=a.fz;
 const double lateral=std::abs(dx*fz-dz*fx);
 const double rlat=b.halfLength*std::abs(b.fx*fz-b.fz*fx)+b.halfWidth*std::abs(b.fz*fz+b.fx*fx);
 const double longitudinal=dx*fx+dz*fz;
 const double rlong=b.halfLength*std::abs(b.fx*fx+b.fz*fz)+b.halfWidth*std::abs(b.fz*fx-b.fx*fz);
 if(lateral>.9+rlat+.15||longitudinal+rlong<0)return 1e6;
 return std::max(0.,longitudinal-rlong-carHalf-margin);
}
// Коридор от стоп-линии до освобождения перекрёстка задним бампером.
// Неподвижная оценка занятости; не навязывается автомобилю игрока.
batch::Box exitCorridor(const traffic::Gate& g){
 constexpr double farEdge=9., length=farEdge+4.4+.5;
 const double yaw=std::atan2(g.normal.x,g.normal.z);
 return batch::box(g.point.x+g.normal.x*length/2,g.point.z+g.normal.z*length/2,
                   yaw,2.1,length);
}
const auto& corridors(){
 static const auto result=[]{
  std::vector<batch::Box> out;
  for(const auto& g:traffic::cityLayout().gates)out.push_back(exitCorridor(g));
  return out;
 }();
 return result;
}
bool blocked(const batch::Box& trial,std::size_t i,const batch::Box& player,const std::array<batch::Box,actorCapacity>& boxes,const std::array<Actor,actorCapacity>& actors){
 if(batch::overlaps({trial,player}))return true;
 for(std::size_t j=0;j<boxes.size();++j)if(j!=i&&actors[j].active&&batch::overlaps({trial,boxes[j]}))return true;
 return false;
}
bool minorPlayer(const State& s){
 return std::abs(std::sin(s.yaw))<.5&&std::abs(s.x)<3.5&&std::abs(s.z-54)<10;
}
bool priorityNear(const Actor& a){return a.active&&a.x>=-20&&a.x<=6;}
bool rightNear(const Actor& a){return a.active&&a.x<=20&&a.x>=-5.7;}
bool northNear(const State& s,double z){
 return std::cos(s.yaw)>.85&&std::abs(s.x)<3.5&&std::abs(s.z-z)<10;
}
bool completing(const Actor& a,std::size_t i,double time){
 // NPC entered on its own green; on main green it is still within crossing.
 return a.active&&(i==2||i==completionIndex)&&std::abs(a.x)<=5.7&&
        traffic::lightAt(time,true)==traffic::Light::Green;
}
bool southApproach(const State& s){
 return std::cos(s.yaw)<-.85&&std::abs(s.x)<3.5&&s.z>=traffic::equalJunctionZ-3.5&&s.z<=traffic::equalJunctionZ+18;
}
}
batch::Box bounds(const Actor& a){return batch::box(a.x,a.z,a.yaw,a.kind==Kind::Car?1.8:.5,a.kind==Kind::Car?4.4:.5);}
batch::Box bounds(const State& s){return batch::box(s.x+1.3*std::sin(s.yaw),s.z+1.3*std::cos(s.yaw),s.yaw,1.8,4.4);}
void Traffic::reset(Scenario scenario){
 scenario_=scenario;evidence_={};encounterStarted_=encounterCleared_=yielded_=earlyEntry_=false;stage_=0;
 for(std::size_t i=0;i<actors_.size();++i){
  const auto& r=routes[i];actors_[i]={Kind::Car,r.x,r.z,r.yaw};
  actors_[i].active=scenario==Scenario::Free||(scenario==Scenario::Priority&&i==priorityIndex)||
    (scenario==Scenario::Right&&i==rightIndex)||(scenario==Scenario::Completion&&i==completionIndex);
 }
 actors_[pedestrianIndex]={Kind::Pedestrian,-4.1,-19,pi/2,0,false,scenario==Scenario::Pedestrian?.8:4,
                           scenario==Scenario::Free||scenario==Scenario::Pedestrian};
 // Начальное состояние: автомобиль законно вошёл в предыдущую фазу и
 // медленно освобождает перекрёсток. Его передняя часть уже за стоп-линией.
 if(scenario==Scenario::Completion)actors_[completionIndex]={Kind::Car,3.2,1.75,-pi/2,.8};
 queries_.clear();hits_.clear();queryActors_.clear();
}
bool Traffic::crossingOccupied()const{
 const auto& ped=actors_[pedestrianIndex];return ped.active&&std::abs(ped.x)<3.75;
}
bool Traffic::pedestrianWarning(const State& s)const{
 if(!crossingOccupied()||std::abs(s.x)>3.5)return false;
 const double f=std::cos(s.yaw),d=(-19.-s.z)*f;
 return std::abs(f)>.7&&d>=-3&&d<=25;
}
void Traffic::advance(const State& player,double time){
 const auto playerBox=bounds(player);
 std::array<batch::Box,actorCapacity> boxes{};
 for(std::size_t j=0;j<actors_.size();++j)boxes[j]=bounds(actors_[j]);
 // Пешеход ждёт по краям; во время перехода приоритет остаётся за ним.
 auto& ped=actors_[pedestrianIndex];
 if(!ped.active||(scenario_==Scenario::Pedestrian&&ped.x>=4.1)){ped.speed=0;}
 else if(ped.wait>0){ped.wait=std::max(0.,ped.wait-dt);ped.speed=0;}
 else{
  Actor next=ped;next.speed=1.25;next.x+=std::sin(ped.yaw)*next.speed*dt;
  if(std::abs(next.x)>=4.1){next.x=std::clamp(next.x,-4.1,4.1);next.yaw=-ped.yaw;next.wait=8;next.speed=0;}
  // Не входит непосредственно под уже движущийся автомобиль.
  const auto nextBox=bounds(next);
  if(!blocked(nextBox,pedestrianIndex,playerBox,boxes,actors_)){
   bool safe=true;
   if(std::abs(ped.x)>=3.75&&std::abs(next.x)<3.75){
    const auto& p=playerBox;
    if(std::abs(p.x-next.x)<3&&std::abs(p.z+19)<carHalf+std::abs(player.speed)*2+2)safe=false;
    for(std::size_t j=0;j<actors_.size();++j){const auto& a=actors_[j];if(a.active&&a.kind==Kind::Car&&std::abs(a.x-next.x)<3&&std::abs(a.z+19)<carHalf+a.speed*2+2)safe=false;}
   }
   if(safe){ped=next;boxes[pedestrianIndex]=nextBox;}else ped.speed=0;
  }else{
   // Вступивший на дорогу пешеход хотел сделать шаг, но его путь пересёк игрок.
   if(crossingOccupied()&&batch::overlaps({nextBox,playerBox})){
    bool other=false;
    for(std::size_t j=0;j<actors_.size();++j)if(j!=pedestrianIndex&&actors_[j].active)
     other|=batch::overlaps({nextBox,boxes[j]});
    if(!other)evidence_.pedestrian=true;
   }
   ped.speed=0;
  }
 }
 for(std::size_t i=0;i<actors_.size();++i){
  if(i==pedestrianIndex||!actors_[i].active)continue;
  auto& a=actors_[i];const auto& r=routes[i];auto& own=boxes[i];double p=along(own);
  if(p>=r.end-1e-6){
   a.speed=0;a.wait+=dt;
   // Возвращаем автомобиль только вдали от игрока (не проверяем видимость).
   Actor start{Kind::Car,r.x,r.z,r.yaw};
   if(scenario_==Scenario::Free&&a.wait>5&&std::hypot(a.x-player.x,a.z-player.z)>25&&std::hypot(start.x-player.x,start.z-player.z)>25){
    const auto startBox=bounds(start);
    if(!blocked(startBox,i,playerBox,boxes,actors_)){a=start;own=startBox;}
   }
   continue;
  }
  double distance=std::max(0.,r.end-p),stopGap=1e6;bool stopSign=false;
  const auto occupied=[&](std::size_t k){
   const auto& corridor=corridors()[k];
   if(batch::overlaps({corridor,playerBox}))return true;
   for(std::size_t j=0;j<boxes.size();++j)
    if(j!=i&&actors_[j].active&&batch::overlaps({corridor,boxes[j]}))return true;
   return false;
  };
  const auto& gates=traffic::cityLayout().gates;
  for(std::size_t k=0;k<gates.size();++k){
   const auto& g=gates[k];
   if(own.fx*g.normal.x+own.fz*g.normal.z<.99||
      std::abs((g.point.x-own.x)*own.fz-(g.point.z-own.z)*own.fx)>.2)continue;
   const double d=coordinate(g.point.x,g.point.z,own)-p-carHalf;
   // После проезда стоп-линии освобождаем перекрёсток.
   if(d<0)continue;
   if(g.signal){
    if(traffic::lightAt(time,r.main)!=traffic::Light::Green||(d<=16&&occupied(k)))distance=std::min(distance,std::max(0.,d-margin));
   }else{
    if(!a.stoppedAtSign){stopGap=std::max(0.,d-margin);stopSign=true;distance=std::min(distance,stopGap);}
    if(d<=16&&(occupied(k)||priorityNear(actors_[priorityIndex])))distance=std::min(distance,std::max(0.,d-margin));
   }
  }
  if(scenario_==Scenario::Free){
   if(i==0&&rightNear(actors_[rightIndex])){
    const double d=traffic::equalJunctionZ-3.5-p-carHalf;
    if(d>=0)distance=std::min(distance,std::max(0.,d-margin));
   }
   if(i==rightIndex){
    const auto& fromNorth=actors_[1];
    const bool northCar=fromNorth.active&&fromNorth.z>=traffic::equalJunctionZ-3.5&&fromNorth.z<=traffic::equalJunctionZ+18;
    const double d=-3.5-p-carHalf;
    if(d>=0&&(northCar||southApproach(player)))distance=std::min(distance,std::max(0.,d-margin));
   }
  }
  if(stopSign&&stopGap<.03&&a.speed<.05){a.wait+=dt;if(a.wait>=1){a.stoppedAtSign=true;a.wait=0;}}
  else a.wait=0;
  if(r.main&&crossingOccupied()){
   const double d=coordinate(0,-19,own)-p-carHalf-2.-margin;
   if(d>=-.001)distance=std::min(distance,std::max(0.,d));
  }
  for(std::size_t j=0;j<actors_.size();++j)if(j!=i&&actors_[j].active)distance=std::min(distance,gap(own,boxes[j]));
  // Сравниваем допустимый шаг без игрока с фактическим ограничением.
  const auto move=[&](double limit){
   const double cap=scenario_==Scenario::Completion&&i==completionIndex?.8:8.;
   const double desired=std::min(cap,std::sqrt(2*3.*limit));
   const double v=std::clamp(desired,std::max(0.,a.speed-4*dt),a.speed+1.8*dt);
   return std::min(limit,v*dt);
  };
  const double unimpeded=move(distance);
  distance=std::min(distance,gap(own,playerBox));
  const double ds=move(distance);
  Actor next=a;next.speed=ds/dt;
  next.x+=own.fx*ds;next.z+=own.fz*ds;
  auto trial=own;trial.x=next.x;trial.z=next.z;
  const bool hitPlayer=batch::overlaps({trial,playerBox});
  if(unimpeded>ds+1e-6)markVehicleConflict(i,player,time);
  if(!blocked(trial,i,playerBox,boxes,actors_)){a=next;own=trial;}
  else{
   if(hitPlayer&&unimpeded>1e-6)markVehicleConflict(i,player,time);
   a.speed=0;
  }
 }
}
void Traffic::markVehicleConflict(std::size_t i,const State& player,double time){
 const auto& a=actors_[i];
 if(i==priorityIndex&&priorityNear(a)&&minorPlayer(player))evidence_.priority=true;
 if(i==rightIndex&&rightNear(a)&&northNear(player,traffic::equalJunctionZ))evidence_.right=true;
 if(completing(a,i,time)&&std::abs(std::cos(player.yaw))>.85&&std::abs(player.x)<3.5&&std::abs(player.z)<10)evidence_.completion=true;
}
bool Traffic::playerContact(const State& old,const State& next,double time){
 const double angle=std::remainder(next.yaw-old.yaw,2*pi);
 const int n=std::max(1,int(std::ceil((std::hypot(next.x-old.x,next.z-old.z)+3.6*std::abs(angle))/.025)));
 queries_.clear();queryActors_.clear();
 // Вычисление геометрии участников один раз на физический шаг, а не на подшаг.
 std::array<batch::Box,actorCapacity> candidates{};
 std::array<std::size_t,actorCapacity> ids{};
 std::size_t count=0;
 for(std::size_t k=0;k<actors_.size();++k){
  const auto& a=actors_[k];if(!a.active)continue;
  const auto b=bounds(a);
  // Радиус корпуса от задней оси + радиус участника; весь отрезок
  // движения покрывается прямоугольником с этим запасом.
  constexpr double reach=3.7+2.4;
  if(b.x>=std::min(old.x,next.x)-reach&&b.x<=std::max(old.x,next.x)+reach&&
     b.z>=std::min(old.z,next.z)-reach&&b.z<=std::max(old.z,next.z)+reach)
   {ids[count]=k;candidates[count++]=b;}
 }
 if(count==0){backend_.evaluate({},hits_);return false;}
 for(int i=1;i<=n;++i){
  const double t=double(i)/n;State s=old;s.x+=(next.x-old.x)*t;s.z+=(next.z-old.z)*t;s.yaw+=angle*t;
  const auto b=bounds(s);
  for(std::size_t j=0;j<count;++j){const auto& other=candidates[j];
   // Дешёвый broad phase: отсеиваем заведомо удалённые прямоугольники.
   if(std::abs(b.x-other.x)<=5&&std::abs(b.z-other.z)<=5){queries_.push_back({b,other});queryActors_.push_back(ids[j]);}
  }
 }
 backend_.evaluate(queries_,hits_);
 bool contact=false;
 for(std::size_t i=0;i<hits_.size();++i)if(hits_[i]){
  contact=true;
  if(queryActors_[i]==pedestrianIndex&&crossingOccupied())evidence_.pedestrian=true;
  if(queryActors_[i]!=pedestrianIndex)markVehicleConflict(queryActors_[i],next,time);
 }
 return contact;
}
void Traffic::updateProgress(const State& player,double time){
 if(scenario_==Scenario::None||scenario_==Scenario::Free)return;
 bool active=false,cleared=false;
 double line=0,exit=0;
 switch(scenario_){
 case Scenario::Pedestrian: active=crossingOccupied();cleared=actors_[pedestrianIndex].x>=3.75;line=-21.;exit=-17.;break;
 case Scenario::Priority: active=priorityNear(actors_[priorityIndex]);cleared=actors_[priorityIndex].x>5.7;line=48.5;exit=57.5;break;
 case Scenario::Right: active=rightNear(actors_[rightIndex]);cleared=actors_[rightIndex].x< -5.7;line=traffic::equalJunctionZ-3.5;exit=traffic::equalJunctionZ+3.5;break;
 case Scenario::Completion: active=completing(actors_[completionIndex],completionIndex,time);cleared=actors_[completionIndex].x< -5.7;line=-5.5;exit=3.5;break;
 default:return;
 }
 if(active)encounterStarted_=true;
 if(encounterStarted_&&cleared)encounterCleared_=true;
 const auto body=bounds(player);
 const double rz=body.halfLength*std::abs(body.fz)+body.halfWidth*std::abs(body.fx);
 const double front=body.z+rz;
 const bool lane=std::abs(player.x-1.75)<.7&&std::cos(player.yaw)>.95;
 // Условие именно упражнения: остановка перед линией во время встречи.
 if(active&&!encounterCleared_&&lane&&front<=line+.001&&front>=line-4&&std::abs(player.speed)<.05)yielded_=true;
 if(!encounterCleared_&&front>line+.001)earlyEntry_=true;
 if(encounterStarted_)stage_=std::max(stage_,1u);
 if(readyToProceed()&&lane&&body.z-rz>exit)stage_=2;
}
bool Traffic::step(const World& world,Vehicle& car,Input input,double time){
 evidence_={};
 const auto old=car.state();advance(old,time);bool contact=world.step(car,input);
 if(playerContact(old,car.state(),time)){car.stopAt(old);contact=true;}
 updateProgress(car.state(),time);return contact;
}
}
