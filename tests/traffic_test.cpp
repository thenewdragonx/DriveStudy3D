#include "traffic.hpp"
#include "sign_mesh.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>
using namespace drive;
using namespace drive::traffic;
namespace {
int count=0;
void check(bool ok,const char* name){if(!ok)throw std::runtime_error(name);++count;std::cout<<"PASS "<<name<<'\n';}
State before(const Gate& g,double d,double speed=5){
 // yaw follows approach; front bumper positioned d meters along normal from line
 const double yaw=std::atan2(g.normal.x,g.normal.z);
 return {g.point.x+g.normal.x*(d-3.5),g.point.z+g.normal.z*(d-3.5),yaw,speed,0};
}
void clockTo(Monitor& m,double time){
 State s=citySpawn();
 for(int i=0;i<int(time*4);++i)m.advance(s,s,.25);
}
void crossing(Monitor& m,std::size_t index,double a=-.1,double b=.1){
 const auto& g=cityLayout().gates.at(index);auto old=before(g,a);auto next=before(g,b);m.advance(old,next,.1);
}
bool contains(const Monitor& m,Code c){return std::any_of(m.events().begin(),m.events().end(),[&](auto& e){return e.code==c;});}
template<class F>bool throws(F f){try{f();return false;}catch(const std::runtime_error&){return true;}}
}
int main(int argc,char** argv){
 if(argc!=2)return 2;
 std::ifstream f(argv[1]);std::ostringstream bytes;bytes<<f.rdbuf();const auto data=bytes.str();
 auto parse=[](const std::string& s){std::istringstream in(s);return loadCatalog(in);};
 const Catalog c=parse(data);
 check(c.entries.size()==8,"catalog size");
 check(c.find("3.24")&&c.find("2.5")&&c.find("5.19.2"),"sign lookup");
 check(!c.find("invalid"),"unknown sign");
 check(c.checked=="2026-12-18"&&c.cityLimit==60&&c.zoneLimit==40,"catalog metadata");
 check(throws([&]{parse(data+"\n@city_limit\t70\n");}),"duplicate metadata rejected");
 check(throws([&]{parse(data+"\n3.24\tspeed\tX\tX\tX\n");}),"duplicate sign rejected");
 check(throws([&]{parse("@checked\t2026-12-18\n@city_limit\t60\n@zone_limit\t40\n");}),"incomplete catalog rejected");
 auto bad=data;bad.replace(bad.find("@zone_limit\t40"),14,"@zone_limit\t99");
 check(throws([&]{parse(bad);}),"zone greater than city rejected");
 auto changed=data;changed.replace(changed.find("@zone_limit\t40"),14,"@zone_limit\t30");
 const auto custom=parse(changed);
 check(custom.zoneLimit==30&&speedLimit(custom,State{1.75,-50,0})==30,"editable zone limit used by monitor");
 auto originalMesh=signMesh(Glyph::Speed,c.zoneLimit),changedMesh=signMesh(Glyph::Speed,custom.zoneLimit);
 bool different=originalMesh.size()!=changedMesh.size();
 if(!different)for(std::size_t i=0;i<originalMesh.size();++i)if(originalMesh[i].x!=changedMesh[i].x||originalMesh[i].y!=changedMesh[i].y){different=true;break;}
 check(different,"editable zone limit changes sign geometry");
 auto crlf=data;std::string win="\xef\xbb\xbf";for(auto ch:crlf){if(ch=='\n')win+='\r';win+=ch;}
 check(parse(win).entries.size()==8,"UTF8 BOM and CRLF");
 auto world=cityWorld();auto spawn=citySpawn();
 check(!world.collides(spawn),"city spawn clear");
 check(world.elevation(55)==0&&world.slope(State{0,50,0})==0,"flat city");
 check(trainingWorld().elevation(55)==1,"parking ramp retained");
 check(!world.collides(State{0,-1,0}),"intersection open");
 check(!world.collides(State{3.6,0,std::numbers::pi/2}),"cross road curb gap");
 check(world.collides(State{3.6,-40,0}),"city curb collision");
 check(!world.collides(State{0,54,std::numbers::pi/2}),"second intersection open");
 check(world.collides(State{0,101,0}),"end boundary");
 check(cityLayout().gates.size()==6,"six stop gates");
 check(cityLayout().signs.size()==12,"twelve placed signs");
 check(cityLayout().marks.size()>40,"road marking geometry");
 check(speedLimit(c,spawn)==60,"city speed");
 check(speedLimit(c,State{1.75,-60,0})==40,"inside speed zone");
 check(speedLimit(c,State{-1.75,-50,std::numbers::pi})==40,"opposite direction speed zone");
 check(speedLimit(c,State{1.75,-26,0})==60,"exit speed zone");
 check(speedLimit(c,State{1.75,-66.3,0})==40,"entry speed zone at vehicle center");
 check(lightAt(0,true)==Light::Red,"all red initial");
 check(lightAt(2,true)==Light::RedYellow&&prohibiting(lightAt(2,true)),"red yellow forbidden");
 check(lightAt(4,true)==Light::Green&&!prohibiting(lightAt(4,true)),"green");
 check(lightAt(21,true)==Light::Yellow&&!prohibiting(lightAt(21,true)),"yellow review");
 check(lightAt(24,true)==Light::Red&&lightAt(24,false)==Light::Red,"all-red changeover");
 check(lightAt(28,false)==Light::Green&&lightAt(28,true)==Light::Red,"cross green");
 check(lightAt(48,true)==lightAt(0,true),"periodic");
 bool conflict=false;for(int i=0;i<4800;++i){auto a=lightAt(i*.01,true),b=lightAt(i*.01,false);if(!prohibiting(a)&&!prohibiting(b))conflict=true;}
 check(!conflict,"no simultaneous permissive directions");
 check(lightAt(std::numeric_limits<double>::quiet_NaN(),true)==Light::Red,"nonfinite phase");
 Monitor m(c);
 State a=spawn,b=spawn;a.speed=b.speed=60./3.6;m.advance(a,b,.01);
 check(m.events().empty(),"exact speed limit");
 b.speed=61./3.6;m.advance(a,b,.01);
 check(m.violations()==1&&contains(m,Code::Speeding),"speeding recorded");
 for(int i=0;i<120;++i)m.advance(b,b,Vehicle::dt);
 check(m.violations()==1,"speed episode deduplicated");
 m.advance(b,a,.01);m.advance(a,b,.01);check(m.violations()==2,"new speeding episode");
 m.reset();check(m.time()==0&&m.events().empty()&&m.violations()==0,"reset");
 crossing(m,0);check(m.violations()==1&&contains(m,Code::RedSignal),"main red crossing");
 const auto& g=cityLayout().gates[0];m.advance(before(g,.1),before(g,.5),.1);
 check(m.violations()==1,"red event deduplicated");
 m.advance(before(g,.5),before(g,-.3),.1);crossing(m,0);
 check(m.violations()==2,"red crossing after reapproach");
 m.reset();clockTo(m,2);crossing(m,0);check(contains(m,Code::RedSignal),"red yellow crossing");
 m.reset();clockTo(m,4);crossing(m,0);check(m.events().empty(),"green crossing permitted");
 m.reset();clockTo(m,21);crossing(m,0);
 check(contains(m,Code::YellowReview)&&m.violations()==0,"yellow separate review");
 m.reset();clockTo(m,4);crossing(m,2);check(contains(m,Code::RedSignal),"cross road red");
 m.reset();clockTo(m,28);crossing(m,2);check(m.events().empty(),"cross road green");
 m.reset();crossing(m,1);check(contains(m,Code::RedSignal),"opposite direction gate");
 m.reset();crossing(m,4);check(contains(m,Code::NoStop),"STOP missed");
 m.reset();const auto& stop=cityLayout().gates[4];auto halted=before(stop,-1,0);
 m.advance(halted,halted,.1);crossing(m,4);
 check(m.events().empty(),"STOP obeyed");
 m.reset();auto far=before(stop,-4,0);m.advance(far,far,.1);crossing(m,4);
 check(contains(m,Code::NoStop),"stop too far not counted");
 m.reset();auto creep=before(stop,-.5,.2);m.advance(creep,creep,.1);crossing(m,4);
 check(contains(m,Code::NoStop),"creeping not counted as stop");
 m.reset();auto touch=before(stop,0,0);m.advance(before(stop,-.1),touch,.1);
 check(m.events().empty(),"touching line is not crossing");
 m.advance(touch,before(stop,.1),.1);check(m.events().empty(),"stop at the edge then proceed");
 m.reset();crossing(m,5);check(contains(m,Code::NoStop),"opposite STOP gate");
 m.reset();auto off1=before(g,-.1),off2=before(g,.1);off1.x+=4;off2.x+=4;m.advance(off1,off2,.1);
 check(m.events().empty(),"off-gate outside lane");
 m.reset();m.advance(spawn,spawn,-.1);auto invalid=spawn;invalid.speed=std::numeric_limits<double>::quiet_NaN();m.advance(spawn,invalid,.1);
 check(m.time()==0&&m.events().empty(),"invalid steps ignored");
 m.reset();for(int i=0;i<1005;++i){m.advance(a,b,.01);m.advance(b,a,.01);}
 check(m.events().size()==1000&&m.total()==1005&&m.violations()==1005,"bounded log retains counters");
 // End-to-end: actual vehicle dynamics, city collisions and rule monitor.
 Vehicle car;car.resetAt(spawn.x,spawn.z);m.reset();bool hit=false;
 for(int i=0;i<2400;++i){auto old=car.state();hit=world.step(car,{1})||hit;m.advance(old,car.state(),Vehicle::dt);}
 check(hit&&car.state().speed==0,"integrated route reaches boundary safely");
 check(contains(m,Code::Speeding)&&contains(m,Code::NoStop),"integrated route logs actual vehicle violations");
 check(m.time()>19.99&&m.time()<20.01,"fixed-step traffic clock");
 // Два независимых эпизода уступания, отсечение дребезга сигнала.
 m.reset();m.advance(spawn,spawn,.1,{true,false});
 for(int i=0;i<10;++i)m.advance(spawn,spawn,.1,{true,false});
 check(m.violations()==1&&contains(m,Code::PedestrianYield),"pedestrian yield episode recorded once");
 m.advance(spawn,spawn,.1,{});m.advance(spawn,spawn,.1,{true,true});
 check(m.violations()==2&&contains(m,Code::PriorityYield),"priority evidence independent; brief gap deduplicated");
 for(int i=0;i<5;++i)m.advance(spawn,spawn,.1,{});
 m.advance(spawn,spawn,.1,{true,true});
 check(m.violations()==4&&m.total()==4,"new yield episodes after clear interval");
 check(std::string(ruleReference(Code::PedestrianYield))=="1.2, 14.1"&&std::string(ruleReference(Code::PriorityYield))=="1.2, 13.9","rule references");
 m.reset();m.advance(spawn,spawn,.1,{true,true});
 check(m.violations()==2&&m.total()==2,"reset clears yield latches");
 // Третий перекрёсток равнозначный: без знаков приоритета, светофора, стоп-линии.
 check(!world.collides(State{3.6,equalJunctionZ,std::numbers::pi/2}),"equal crossing open");
 check(world.collides(State{3.6,equalJunctionZ-9.,0}),"curb retained outside equal crossing");
 bool controls=false;
 for(const auto& gate:cityLayout().gates)controls|=std::abs(gate.point.z-equalJunctionZ)<7;
 for(const auto& sign:cityLayout().signs)controls|=std::abs(sign.position.z-equalJunctionZ)<7;
 check(!controls,"equal crossing has no priority controls");
 m.reset();m.advance(spawn,spawn,.1,{false,false,true,true});
 for(int i=0;i<10;++i)m.advance(spawn,spawn,.1,{false,false,true,true});
 check(m.violations()==2&&contains(m,Code::RightYield)&&contains(m,Code::CompletionYield),"new conflicts independently latched");
 for(int i=0;i<6;++i)m.advance(spawn,spawn,.1,{});
 m.advance(spawn,spawn,.1,{false,false,true,true});
 check(m.violations()==4,"new conflicts can recur after clearance");
 check(std::string(ruleReference(Code::RightYield))=="1.2, 13.11"&&std::string(ruleReference(Code::CompletionYield))=="1.2, 13.8","new rule references");
 // Законный въезд на зелёный, завершение на уже запрещающий сигнал.
 m.reset();clockTo(m,44);crossing(m,3);
 auto inJunction=before(cityLayout().gates[3],4.,2.);
 clockTo(m,4); // elapsed >48, cross signal red
 auto exitJunction=before(cityLayout().gates[3],13.,2.);
 m.advance(inJunction,exitJunction,.1);
 check(m.events().empty()&&lightAt(m.time(),false)==Light::Red,"legal entry not penalized on red exit");
 for(const auto& e:c.entries){
  auto mesh=signMesh(e.glyph,c.zoneLimit);
  check(!mesh.empty()&&mesh.size()%3==0&&std::all_of(mesh.begin(),mesh.end(),[](auto v){return std::isfinite(v.x)&&std::isfinite(v.y)&&std::abs(v.x)<=.6f&&std::abs(v.y)<=.6f&&v.r>=0&&v.r<=1&&v.g>=0&&v.g<=1&&v.b>=0&&v.b<=1;}),"sign mesh vertices");
 }
 std::cout<<count<<" checks passed\n";
}
