#include "training.hpp"
#include "traffic.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>
using namespace drive;
using namespace drive::training;
namespace {
int tests=0;
void check(bool b,const char* msg){if(!b)throw std::runtime_error(msg);++tests;std::cout<<"PASS "<<msg<<'\n';}
template<class T>bool throws(T f){try{f();return false;}catch(const std::exception&){return true;}}
State goalState(const Definition& d){
 return {d.goal.x-1.3*std::sin(d.goal.yaw),d.goal.z-1.3*std::cos(d.goal.yaw),d.goal.yaw,0,0};
}
void hold(Session& s,State state,double dt=.1,int ticks=10){
 for(int i=0;i<ticks;++i)s.advance(state,state,{0,1},false,0,0,dt);
}
struct Harness{
 World world;Vehicle car;traffic::Monitor monitor;Session session;bool city;ambient::Traffic trafficSim{batch::Mode::Cpu};
 Harness(Exercise id,const traffic::Catalog& cat):world(exerciseWorld(id)),monitor(cat),session(id,Mode::Practice),city(session.plan().city){
  const auto start=session.plan().start;car.resetAt(start.x,start.z,start.yaw);trafficSim.reset(trafficScenario(id));
 }
 void step(Input u){
  auto a=car.state();const bool dynamic=trafficSim.scenario()!=ambient::Scenario::None;
  bool contact=dynamic?trafficSim.step(world,car,u,monitor.time()):world.step(car,u);
  if(city)monitor.advance(a,car.state(),Vehicle::dt,dynamic?trafficSim.evidence():traffic::YieldEvidence{});
  session.advance(a,car.state(),u,contact,city?monitor.violations():0,city?monitor.total()-monitor.violations():0,Vehicle::dt,dynamic?trafficSim.stage():0);
 }
 void go(double speed,double steer=0,int gear=1){
  const double actual=car.state().speed*gear,error=speed-actual;
  Input u{};u.gear=gear;u.steer=steer;
  if(error>.05)u.throttle=std::clamp(.12+.5*error,0.,.85);
  else if(error<-.015)u.brake=std::clamp(-error*.45,0.,1.);
  step(u);
 }
 void stop(int gear=1){for(int i=0;i<240&&session.running();++i)step({0,1,0,gear});}
 void describe() const {
  const auto& s=car.state();const auto& r=session.record();
  std::cout<<"  endpoint "<<s.x<<","<<s.z<<" yaw "<<s.yaw<<" time "<<r.metrics.elapsed<<" score "<<r.score<<" contacts "<<r.metrics.contacts<<" rules "<<r.metrics.violations<<" reverse "<<r.metrics.reverseDistance<<" rollback "<<r.metrics.rollback<<" route "<<r.metrics.routeStage<<" outcome "<<int(r.outcome)<<'\n';
 }
};
void straight(Harness& h,double cap){
 const double goal=goalState(h.session.plan()).z;
 for(int i=0;i<120*80&&h.session.running();++i){
  const double remaining=goal-h.car.state().z;
  if(remaining<.16){h.stop();break;}
  h.go(std::min(cap,std::sqrt(2*.85*std::max(remaining-.08,0.))));
 }
 h.describe();
}
}
int main(int argc,char** argv){
 if(argc!=2)return 2;
 std::ifstream file(argv[1]);auto catalog=traffic::loadCatalog(file);
 check(definitions().size()==10,"ten exercises");
 for(const auto& d:definitions()){
  auto world=exerciseWorld(d.exercise);
  check(findDefinition(d.id)==&d,"stable definition lookup");
  check(!world.collides(d.start),"collision-free spawn");
  check(!world.collides(goalState(d)),"collision-free goal");
  check(inside(d.goal,goalState(d)),"whole-body goal fits");
  State bad=goalState(d);bad.yaw+=.6;check(!inside(d.goal,bad),"heading requirement");
  State edge=goalState(d);edge.x+=5;check(!inside(d.goal,edge),"body outside box");
 }
 check(!findDefinition("bogus"),"unknown exercise id");
 const auto& d=definition(Exercise::Parallel);
 auto edge=goalState(d);edge.x+=.41;
 check(!inside(d.goal,edge),"parallel body not fully within bounds");
 check(inside(d.goal,goalState(d))&&goalDistance(d.goal,goalState(d))<1e-9,"goal center distance");
 Session s(Exercise::Smooth,Mode::Practice);
 auto g=goalState(s.plan());g.speed=.06;s.advance(g,g,{},false,0,0,.1);
 check(s.record().metrics.goalHold==0,"moving not stationary");
 g.speed=0;hold(s,g,.1,9);check(s.running(),"hold shorter than second");
 hold(s,g,.1,1);check(s.record().outcome==Outcome::Failed,"minimum peak speed requirement");
 check(s.record().finish==Finish::Goal,"goal reached but conditions failed");
 auto before=s.record().metrics.elapsed;s.advance(g,g,{},false,0,0,.1);check(s.record().metrics.elapsed==before,"completed immutable");
 Session collisions(Exercise::Parallel,Mode::Exam);
 State start=collisions.plan().start;
 for(int i=0;i<20;++i)collisions.advance(start,start,{},true,0,0,.01);
 check(collisions.record().metrics.contacts==1,"contact episode deduplicated");
 collisions.advance(start,start,{},false,0,0,.1);collisions.advance(start,start,{},true,0,0,.1);
 check(collisions.record().metrics.contacts==1,"brief gap no new collision");
 for(int i=0;i<3;++i)collisions.advance(start,start,{},false,0,0,.11);
 collisions.advance(start,start,{},true,0,0,.1);
 check(collisions.record().metrics.contacts==2&&collisions.record().score==50,"second collision and penalty");
 Session harsh(Exercise::Smooth,Mode::Practice);State hard=harsh.plan().start;hard.acceleration=-6;
 for(int i=0;i<10;++i)harsh.advance(hard,hard,{},false,0,0,.05);
 check(harsh.record().metrics.harsh==1&&harsh.record().score==95,"harsh episode counted");
 hard.acceleration=0;harsh.advance(hard,hard,{},false,0,0,.1);
 hard.acceleration=4;harsh.advance(hard,hard,{},false,0,0,.21);
 check(harsh.record().metrics.harsh==2,"separate harsh episode");
 Session timer(Exercise::Hill,Mode::Exam);auto pose=timer.plan().start;
 timer.advance(pose,pose,{},false,0,0,std::numeric_limits<double>::quiet_NaN());
 check(timer.record().metrics.elapsed==0,"invalid step ignored");
 for(int i=0;i<300;++i)timer.advance(pose,pose,{},false,0,0,.25);
 check(timer.record().outcome==Outcome::Failed&&timer.record().finish==Finish::Timeout,"timeout failure");
 Session hill(Exercise::Hill,Mode::Practice);pose=hill.plan().start;
 for(int i=0;i<8;++i)hill.advance(pose,pose,{0,1},false,0,0,.1);
 check(hill.record().metrics.hillHeld,"brake hold prerequisite");
 State back=pose;back.z-=.31;hill.advance(pose,back,{},false,0,0,.1);
 check(hill.record().metrics.rollback>.30&&!hill.requirementsMet(),"excess rollback");
 Session reverse(Exercise::ReverseBay,Mode::Exam);auto a=reverse.plan().start,b=a;b.z-=2.1;b.speed=-1;
 reverse.advance(a,b,{0,0,0,1},false,0,0,.1);
 check(reverse.record().metrics.reverseDistance==0,"rollback not counted as reverse gear");
 reverse.advance(a,b,{0,0,0,-1},false,0,0,.1);
 check(reverse.record().metrics.reverseDistance>2&&reverse.requirementsMet(),"reverse distance");
 Session review(Exercise::City,Mode::Practice);a=review.plan().start;
 review.advance(a,a,{},false,0,3,.1);
 check(review.record().score==100&&review.record().metrics.reviews==3,"yellow review no penalty");
 review.advance(a,a,{},false,1,3,.1);check(review.record().score==75,"traffic penalty");
 review.abort();check(review.record().outcome==Outcome::Aborted&&review.record().finish==Finish::Cancelled,"abort result");
 review.abort();check(review.record().outcome==Outcome::Aborted,"abort idempotent");
 // Actual vehicle trajectories, not fabricated completion snapshots.
 Harness smooth(Exercise::Smooth,catalog);straight(smooth,4.5);
 check(smooth.session.record().outcome==Outcome::Passed,"actual smooth run passes");
 Harness precise(Exercise::PreciseStop,catalog);straight(precise,5.5);
 check(precise.session.record().outcome==Outcome::Passed,"actual precise stop passes");
 Harness uphill(Exercise::Hill,catalog);
 for(int i=0;i<120;++i)uphill.step({0,1});
 straight(uphill,2);
 check(uphill.session.record().outcome==Outcome::Passed,"actual hill run passes");
 // A parallel reverse S-curve at full steering, small speed.
 Harness parallel(Exercise::Parallel,catalog);
 const double radius=2.65/std::tan(35*std::numbers::pi/180),turn=std::acos(1-3.6/(2*radius));
 for(int i=0;i<4000&&parallel.session.running()&&parallel.car.state().yaw> -turn;++i)parallel.go(.75,1,-1);
 for(int i=0;i<4000&&parallel.session.running()&&parallel.car.state().yaw<-.001;++i)parallel.go(.75,-1,-1);
 parallel.stop(-1);parallel.describe();
 check(parallel.session.record().outcome==Outcome::Passed,"actual parallel S-curve passes");
 Harness bay(Exercise::ReverseBay,catalog);
 for(int i=0;i<4000&&bay.session.running()&&bay.car.state().yaw> -std::numbers::pi/2;++i)bay.go(.75,1,-1);
 for(int i=0;i<4000&&bay.session.running()&&bay.car.state().x<8.19;++i)bay.go(.65,0,-1);
 bay.stop(-1);bay.describe();
 check(bay.session.record().outcome==Outcome::Passed,"actual perpendicular reverse bay passes");
 // Follow city lane, fixed conservative speed, stop before STOP, then finish.
 Harness city(Exercise::City,catalog);bool stopDone=false;int stopTicks=0;
 for(int i=0;i<180*120&&city.session.running();++i){
  const auto& st=city.car.state();
  const double remaining=goalState(city.session.plan()).z-st.z;
  if(remaining<.17){city.stop();break;}
  double target=std::min(8.,std::sqrt(2*.85*std::max(remaining-.08,0.)));
  const double distSignal=-5.5-(st.z+3.5);
  if(distSignal>0&&traffic::lightAt(city.monitor.time(),true)!=traffic::Light::Green)
      target=std::min(target,std::sqrt(2*.9*std::max(distSignal-.6,0.)));
  const double distStop=48.5-(st.z+3.5);
  if(!stopDone){
      target=std::min(target,std::sqrt(2*.9*std::max(distStop-.6,0.)));
      if(distStop>=0&&distStop<2&&std::abs(st.speed)<.05){if(++stopTicks>=120)stopDone=true;}
      else stopTicks=0;
  }
  if(target<=.015)city.step({0,1});else city.go(target);
 }
 city.describe();check(city.session.record().outcome==Outcome::Passed&&city.session.record().metrics.routeStage==2,"actual city route passes both gates");
 // Реальные траектории двух динамических упражнений.
 std::vector<Record> dynamicRecords;
 for(const auto id:{Exercise::Pedestrian,Exercise::Priority,Exercise::Right,Exercise::Completion}){
  Harness h(id,catalog);const bool ped=id==Exercise::Pedestrian,right=id==Exercise::Right,completion=id==Exercise::Completion;
  const double line=ped?-21.:right?traffic::equalJunctionZ-3.5:completion?-5.5:48.5;
  int stopTicks=0;bool released=false,stoppedDuringEncounter=false;
  for(int i=0;i<90*120&&h.session.running();++i){
   const auto& st=h.car.state();
   const auto& actor=h.trafficSim.actors()[ped?ambient::pedestrianIndex:right?ambient::rightIndex:completion?ambient::completionIndex:ambient::priorityIndex];
   const bool clear=ped?actor.x>=3.75:(right||completion)?actor.x< -5.7:actor.x>5.7;
   const double remaining=goalState(h.session.plan()).z-st.z;
   if(remaining<.16){h.stop();break;}
   double target=std::min(4.,std::sqrt(2*.85*std::max(remaining-.08,0.)));
   const double dist=line-(st.z+3.5);
   if(!released){
    target=std::min(target,std::sqrt(2*.9*std::max(dist-.6,0.)));
    if(dist>=0&&dist<2&&std::abs(st.speed)<.05){
     ++stopTicks;
     stoppedDuringEncounter|=h.trafficSim.stage()==1&&!clear;
    }else stopTicks=0;
    if(clear&&stopTicks>=120&&(!completion||traffic::lightAt(h.monitor.time(),true)==traffic::Light::Green))released=true;
   }
   if(target<=.015)h.step({0,1});else h.go(target);
  }
  h.describe();
  check(stoppedDuringEncounter,"stopped during encounter before line");
  check(h.session.record().outcome==Outcome::Passed&&h.session.record().metrics.routeStage==2,ped?"actual pedestrian lesson passes":right?"actual right-priority lesson passes":completion?"actual completion lesson passes":"actual priority lesson passes");
  check(h.monitor.violations()==0&&h.session.record().metrics.contacts==0,"no violations or contacts");
  dynamicRecords.push_back(h.session.record());
  Session missed(id,Mode::Practice);
  hold(missed,goalState(missed.plan()));
  check(missed.record().outcome==Outcome::Failed&&!missed.requirementsMet(),"goal without encounter not accepted");
 }
 // Контроль истории для нового вида упражнения без изменения формата.
 std::ostringstream dynamicOut;writeHistory(dynamicOut,dynamicRecords);
 std::istringstream dynamicIn(dynamicOut.str());auto dynamicLoaded=readHistory(dynamicIn);
 check(dynamicLoaded.size()==4&&dynamicLoaded[0].exercise==Exercise::Pedestrian&&dynamicLoaded[1].metrics.routeStage==2&&dynamicLoaded[3].exercise==Exercise::Completion&&dynamicLoaded[3].metrics.routeStage==2,"dynamic results history round trip");
 check(throws([&]{auto invalid=dynamicRecords[0];invalid.metrics.routeStage=1;appendHistory(dynamicRecords,invalid);}),"inconsistent dynamic completion rejected");
 // Не считать сам факт присутствия пешехода нарушением.
 Harness through(Exercise::Pedestrian,catalog);straight(through,8.);
 check(through.session.record().outcome!=Outcome::Passed,"early crossing fails exercise even without legal event");
 // Провоцируем помеху реальным движением к точке внутри перехода / перекрёстка.
 for(const auto id:{Exercise::Pedestrian,Exercise::Priority,Exercise::Right}){
  Harness h(id,catalog);const bool ped=id==Exercise::Pedestrian,right=id==Exercise::Right;
  const double targetZ=ped?-20.3:right?traffic::equalJunctionZ:51.;
  for(int i=0;i<120*20&&h.session.running();++i){
   const double remaining=targetZ-h.car.state().z;
   const double v=std::min(5.,std::sqrt(2*.85*std::max(remaining-.06,0.)));
   if(v<.015)h.step({0,1});else h.go(v);
   if(h.monitor.violations()>1)break;
  }
  const auto code=ped?traffic::Code::PedestrianYield:right?traffic::Code::RightYield:traffic::Code::PriorityYield;
  check(std::any_of(h.monitor.events().begin(),h.monitor.events().end(),[&](const auto& e){return e.code==code;}),
        ped?"actual driving obstruction records pedestrian yield error":right?"actual driving obstruction records right yield error":"actual driving obstruction records priority yield error");
  check(h.session.record().metrics.violations>0&&h.session.record().score<=75,"yield error reaches training score");
 }
 // History: completed, failed, aborted, cap, round-trip, malformed input.
 std::vector<Record> history;auto passed=smooth.session.record();passed.timestamp=1700000000;
 appendHistory(history,passed);appendHistory(history,review.record());appendHistory(history,timer.record());
 check(history.size()==3,"completed records appended");
 std::ostringstream out;writeHistory(out,history);
 std::istringstream in(out.str());auto loaded=readHistory(in);
 check(loaded.size()==3&&loaded[0].timestamp==passed.timestamp&&loaded[0].outcome==Outcome::Passed,"history round trip");
 check(std::abs(loaded[0].metrics.distance-passed.metrics.distance)<1e-9&&std::abs(loaded[0].metrics.finalDistance-passed.metrics.finalDistance)<1e-9&&loaded[1].metrics.reviews==3,"history metric precision");
 check(throws([&]{auto invalid=passed;invalid.metrics.goalHold=0;appendHistory(history,invalid);}),"inconsistent passed record rejected");
 check(throws([&]{Session running(Exercise::Smooth,Mode::Practice);appendHistory(history,running.record());}),"running result rejected");
 check(throws([&]{std::istringstream bad("wrong\n");readHistory(bad);}),"bad version rejected");
 check(throws([&]{std::istringstream bad("DriveStudy3D-history-v1\n1 garbage\n");readHistory(bad);}),"malformed history rejected");
 check(throws([&]{auto invalid=passed;invalid.score=1;appendHistory(history,invalid);}),"inconsistent score rejected");
 for(int i=0;i<510;++i){auto r=passed;r.timestamp=i;appendHistory(history,r);}
 check(history.size()==historyCapacity&&history.front().timestamp==10&&history.back().timestamp==509,"bounded history retains newest");
 std::cout<<tests<<" checks passed\n";
}
