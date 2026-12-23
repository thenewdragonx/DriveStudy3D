#include "ambient.hpp"
#include "traffic.hpp"
#include <iostream>
#include <stdexcept>
#include <cmath>
#include <numbers>
using namespace drive;
void check(bool v,const char* n){if(!v)throw std::runtime_error(n);std::cout<<"PASS "<<n<<'\n';}
int main(){
 auto w=traffic::cityWorld();Vehicle player;player.resetAt(1.75,-85);ambient::Traffic t(batch::environmentMode());
 check(t.actors().size()==7,"six vehicles and pedestrian");
 const auto start=t.actors()[0];
 bool safe=true,moved=false,crossed=false,waitedRed=false,walked=false,occupied=false,stopped=false,signalsSafe=true;
 for(int i=0;i<120*150;++i){
  const double time=i*Vehicle::dt;
  const auto old=t.actors();safe&=!t.step(w,player,{},time);
  const auto& as=t.actors();
  moved|=as[0].z>start.z+1;walked|=std::abs(as[4].x+4.1)>1;
  occupied|=t.crossingOccupied();
  for(std::size_t j=0;j<as.size();++j){
   safe&=!batch::overlaps({ambient::bounds(as[j]),ambient::bounds(player.state())});
   for(std::size_t k=0;k<j;++k)safe&=!batch::overlaps({ambient::bounds(as[j]),ambient::bounds(as[k])});
   if(as[j].kind==ambient::Kind::Car){
    for(const auto& g:traffic::cityLayout().gates)if(g.signal&&std::sin(as[j].yaw)*g.normal.x+std::cos(as[j].yaw)*g.normal.z>.99&&std::abs((as[j].x-g.point.x)*g.normal.z-(as[j].z-g.point.z)*g.normal.x)<.2){
     const auto progress=[&](const ambient::Actor& a){return (a.x-g.point.x)*g.normal.x+(a.z-g.point.z)*g.normal.z+2.2;};
     if(progress(old[j])<=0&&progress(as[j])>0)signalsSafe&=traffic::lightAt(time,g.mainAxis)==traffic::Light::Green;
    }
    State s{as[j].x-1.3*std::sin(as[j].yaw),as[j].z-1.3*std::cos(as[j].yaw),as[j].yaw};safe&=!w.collides(s);}
  }
  if(as[2].x>-8.1&&as[2].x<-7.9&&as[2].speed<.06&&time<28)waitedRed=true;
  if(old[2].x+2.2<=-5.5&&as[2].x+2.2>-5.5){crossed=true;}
  stopped|=as[0].stoppedAtSign||as[1].stoppedAtSign;
 }
 check(moved,"vehicles advance");check(walked&&occupied,"pedestrian crosses");
 check(waitedRed,"cross vehicle waits at red");check(crossed,"cross vehicle proceeds");
 check(stopped,"vehicles stop at second intersection");check(signalsSafe,"NPC stop lines crossed only on green");
 check(safe,"150 seconds without overlaps or curb penetration");
 t.reset();check(t.actors()[0].z==start.z&&!t.crossingOccupied(),"deterministic reset");
 // Намеренно въезжаем сзади в остановившуюся на красном машину. 
 player.resetAt(1.75,-85);
 bool contact=false; bool nonpenetrating=true;
 for(int i=0;i<120*30;++i){
  contact|=t.step(w,player,{1},i*Vehicle::dt);
  for(const auto& a:t.actors())nonpenetrating&=!batch::overlaps({ambient::bounds(a),ambient::bounds(player.state())});
  if(contact)break;
 }
 check(contact,"player traffic collision");check(nonpenetrating&&player.state().speed==0,"collision rolls back player");
 t.reset();player.resetAt(1.75,-35);
 for(int i=0;i<120*8;++i)t.step(w,player,{},i*Vehicle::dt);
 check(t.pedestrianWarning(player.state()),"pedestrian approach warning");

 // При зелёном сигнале перекрёсток занят игроком: не пересекать стоп-линию.
 t.reset();player.resetAt(0,-1.3,0);
 bool blockedGreen=true,approached=false;
 for(int i=0;i<120*44;++i){
  t.step(w,player,{},i*Vehicle::dt);
  const auto& a=t.actors()[2];
  if(i>=120*28){blockedGreen&=a.x+2.2<=-5.5;approached|=a.x>-9&&a.speed<.1;}
 }
 check(blockedGreen&&approached,"green but occupied junction stays closed");
 player.resetAt(1.75,-85);
 bool released=false;
 for(int i=120*44;i<120*95;++i){t.step(w,player,{},i*Vehicle::dt);released|=t.actors()[2].x+2.2>-5.5;}
 check(released,"junction released on later green");
 // Заблокирован именно выезд из перекрёстка, не только его центр.
 t.reset();player.resetAt(1.75,6,0);
 bool blockedExit=true,waiting=false;
 for(int i=0;i<120*100;++i){
  t.step(w,player,{},i*Vehicle::dt);
  const auto& a=t.actors()[0];
  blockedExit&=a.z+2.2<=-5.5;
  waiting|=a.z>-9&&a.speed<.1;
 }
 check(blockedExit&&waiting,"downstream obstruction prevents junction entry");
 // Расчёт далеко от участников проходит без ненужных SAT-запросов.
 t.reset();player.resetAt(1.75,-85);
 const auto before=t.backend().stats().emptyBatches;
 t.step(w,player,{},0);
 check(t.backend().stats().emptyBatches==before+1,"broad phase skips remote actors");

 // STOP не открывает перекрёсток, если после него всё ещё стоит игрок.
 t.reset();player.resetAt(1.75,62,0);
 bool stopWait=false,noEntry=true;
 for(int i=0;i<120*110;++i){
  t.step(w,player,{},i*Vehicle::dt);
  const auto& a=t.actors()[0];
  noEntry&=a.z+2.2<=48.5;
  stopWait|=a.stoppedAtSign&&a.z>45&&a.speed<.1;
 }
 check(stopWait&&noEntry,"STOP waits despite completed stop when exit blocked");
 player.resetAt(1.75,-85);
 bool passedStop=false;
 for(int i=120*110;i<120*130;++i){
  t.step(w,player,{},i*Vehicle::dt);passedStop|=t.actors()[0].z+2.2>48.5;
 }
 check(passedStop,"STOP proceeds after exit clears");

 // Новые ситуации используют ровно одного участника и не переносят прежнюю сцену.
 for(auto scene:{ambient::Scenario::Pedestrian,ambient::Scenario::Priority,ambient::Scenario::Right,ambient::Scenario::Completion}){
  t.reset(scene);std::size_t active=0;for(const auto& actor:t.actors())active+=actor.active;
  check(active==1&&t.stage()==0&&!t.evidence().pedestrian&&!t.evidence().priority,"isolated scenario reset");
 }
 // На зебре стоящий автомобиль перекрывает путь уже идущего пешехода.
 t.reset(ambient::Scenario::Pedestrian);player.resetAt(1.75,-32);
 for(int i=0;i<120*3;++i)t.step(w,player,{},i*Vehicle::dt);
 check(t.crossingOccupied()&&t.actors()[ambient::pedestrianIndex].x<0,"pedestrian has entered road");
 player.resetAt(1.75,-20.3);
 bool pedEvidence=false,noncontact=true;
 for(int i=120*3;i<120*9;++i){
  noncontact&=!t.step(w,player,{},i*Vehicle::dt);
  pedEvidence|=t.evidence().pedestrian;
 }
 check(pedEvidence&&noncontact,"pedestrian forced to stop by stationary obstruction");
 check(!t.evidence().priority,"pedestrian conflict not mislabeled priority");
 // Стоянка перед переходом не создаёт помехи.
 t.reset(ambient::Scenario::Pedestrian);player.resetAt(1.75,-25.2);
 bool unnecessary=false;
 for(int i=0;i<120*10;++i){t.step(w,player,{},i*Vehicle::dt);unnecessary|=t.evidence().pedestrian;}
 check(!unnecessary&&t.actors()[ambient::pedestrianIndex].x>=4.1,"pedestrian passes without false violation");
 // Автомобиль на главной реально вынужден уменьшить допустимый шаг.
 t.reset(ambient::Scenario::Priority);player.resetAt(1.75,51);
 bool priorityEvidence=false;
 for(int i=0;i<120*12;++i){t.step(w,player,{},i*Vehicle::dt);priorityEvidence|=t.evidence().priority;}
 check(priorityEvidence&&t.actors()[ambient::priorityIndex].speed<.05,"priority vehicle forced to slow or stop");
 check(!t.evidence().pedestrian,"priority conflict not mislabeled pedestrian");
 player.resetAt(1.75,38);
 bool clearPriority=false;
 for(int i=120*12;i<120*22;++i){t.step(w,player,{},i*Vehicle::dt);clearPriority|=t.actors()[ambient::priorityIndex].x>5.7;}
 check(clearPriority,"priority road vehicle proceeds after removal");
 t.reset(ambient::Scenario::Priority);player.resetAt(1.75,44.4);bool falsePriority=false;
 for(int i=0;i<120*12;++i){t.step(w,player,{},i*Vehicle::dt);falsePriority|=t.evidence().priority;}
 check(!falsePriority&&t.actors()[ambient::priorityIndex].x>5.7,"waiting at STOP does not impede priority vehicle");
 t.reset(ambient::Scenario::None);std::size_t active=0;for(const auto& a:t.actors())active+=a.active;
 check(active==0,"old exercises have no actors");

 // Равнозначный перекрёсток: водитель прямо блокирует автомобиль справа.
 t.reset(ambient::Scenario::Right);player.resetAt(1.75,traffic::equalJunctionZ);
 bool right=false,noContact=true;
 for(int i=0;i<120*12;++i){
  noContact&=!t.step(w,player,{},i*Vehicle::dt);
  right|=t.evidence().right;
 }
 check(right&&noContact&&t.actors()[ambient::rightIndex].speed<.05,"right vehicle actually impeded");
 check(!t.evidence().priority&&!t.evidence().completion&&!t.evidence().pedestrian,"right event distinct");
 t.reset(ambient::Scenario::Right);player.resetAt(1.75,traffic::equalJunctionZ-8.);
 bool falseRight=false;
 for(int i=0;i<120*12;++i){t.step(w,player,{},i*Vehicle::dt);falseRight|=t.evidence().right;}
 check(!falseRight&&t.actors()[ambient::rightIndex].x< -5.7,"waiting before equal crossing no error");
 // Изолированное завершение проезда — машина уже внутри, пересекает путь
 // после смены сигнала; на зелёном блокируется игроком с северного подхода.
 t.reset(ambient::Scenario::Completion);player.resetAt(-1.75,2.5,std::numbers::pi);
 bool completion=false,premature=false;
 for(int i=0;i<120*12;++i){
  t.step(w,player,{},i*Vehicle::dt);
  if(i<120*4)premature|=t.evidence().completion;
  else completion|=t.evidence().completion;
 }
 check(!premature&&completion,"completion obstruction measured only on green");
 player.resetAt(1.75,-12);
 for(int i=120*12;i<120*26;++i)t.step(w,player,{},i*Vehicle::dt);
 check(t.actors()[ambient::completionIndex].x< -5.7,"late car clears after obstruction removed");
 t.reset(ambient::Scenario::Completion);player.resetAt(1.75,-10);
 bool falseCompletion=false,occupiedAtGreen=false,clearedOnRed=false;
 for(int i=0;i<120*14;++i){
  t.step(w,player,{},i*Vehicle::dt);
  falseCompletion|=t.evidence().completion;
  if(i==120*4)occupiedAtGreen=t.actors()[ambient::completionIndex].x> -5.7;
  if(t.actors()[ambient::completionIndex].x< -5.7&&traffic::lightAt(i*Vehicle::dt,false)==traffic::Light::Red)clearedOnRed=true;
 }
 check(!falseCompletion&&occupiedAtGreen&&clearedOnRed,"waiting on green allows completion without error");
}
