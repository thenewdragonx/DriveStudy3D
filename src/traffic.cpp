#include "traffic.hpp"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <utility>
namespace drive::traffic {
namespace {
constexpr double zoneStart=-65,zoneEnd=-29,halfRoad=3.5,carFront=3.5,carRear=-.9;
constexpr double stopDistance=3.0,stopSpeed=.05,eps=1e-6;
constexpr std::size_t maxEvents=1000;
const std::array<std::pair<std::string_view,Glyph>,8> glyphs{{
 {"speed",Glyph::Speed},{"end_speed",Glyph::EndSpeed},{"stop",Glyph::Stop},{"yield",Glyph::Yield},
 {"priority",Glyph::Priority},{"cross_right",Glyph::CrossRight},{"cross_left",Glyph::CrossLeft},{"stop_line",Glyph::StopLine}}};
std::vector<std::string> split(const std::string& line){
 std::vector<std::string> fields; std::size_t a=0;
 for(;;){const auto b=line.find('\t',a);fields.push_back(line.substr(a,b==std::string::npos?b:b-a));if(b==std::string::npos)break;a=b+1;}
 return fields;
}
int number(const std::string& s){
 int v=0;auto [end,ec]=std::from_chars(s.data(),s.data()+s.size(),v);
 if(ec!=std::errc{}||end!=s.data()+s.size()||v<5||v>130)throw std::runtime_error("invalid speed");
 return v;
}
double dot(Point a,Point b){return a.x*b.x+a.z*b.z;}
Point sub(Point a,Point b){return {a.x-b.x,a.z-b.z};}
Point lerp(Point a,Point b,double t){return {a.x+(b.x-a.x)*t,a.z+(b.z-a.z)*t};}
Point front(const State& s){return {s.x+carFront*std::sin(s.yaw),s.z+carFront*std::cos(s.yaw)};}
Point center(const State& s){constexpr double c=(carFront+carRear)/2;return {s.x+c*std::sin(s.yaw),s.z+c*std::cos(s.yaw)};}
double lateral(Point p,const Gate& g){return dot(sub(p,g.point),{g.normal.z,-g.normal.x});}
double signedDistance(Point p,const Gate& g){return dot(sub(p,g.point),g.normal);}
bool finite(const State& s){return std::isfinite(s.x)&&std::isfinite(s.z)&&std::isfinite(s.yaw)&&std::isfinite(s.speed);}
}
const Entry* Catalog::find(const std::string& id) const{for(const auto& e:entries)if(e.id==id)return &e;return nullptr;}
Catalog loadCatalog(std::istream& input){
 Catalog c;std::string line;bool city=false,zone=false;std::size_t count=0;
 while(std::getline(input,line)){
  if(++count>512||line.size()>4096)throw std::runtime_error("catalog size limit");
  if(!line.empty()&&line.back()=='\r')line.pop_back();
  if(count==1&&line.starts_with("\xef\xbb\xbf"))line.erase(0,3);
  if(line.empty()||line[0]=='#')continue;
  auto f=split(line);
  if(f[0].starts_with('@')){
   if(f.size()!=2||f[1].empty())throw std::runtime_error("invalid metadata");
   if(f[0]=="@checked"&&c.checked.empty()){
    if(f[1].size()!=10||f[1][4]!='-'||f[1][7]!='-'||!std::all_of(f[1].begin(),f[1].end(),[](char x){return (x>='0'&&x<='9')||x=='-';}))throw std::runtime_error("invalid checked date");
    c.checked=f[1];
   }else if(f[0]=="@city_limit"&&!city){c.cityLimit=number(f[1]);city=true;}
   else if(f[0]=="@zone_limit"&&!zone){c.zoneLimit=number(f[1]);zone=true;}
   else throw std::runtime_error("unknown or duplicate metadata");
   continue;
  }
  if(f.size()!=5||std::any_of(f.begin(),f.end(),[](const auto& x){return x.empty();})||c.find(f[0]))throw std::runtime_error("invalid catalog row");
  auto g=std::find_if(glyphs.begin(),glyphs.end(),[&](const auto& x){return x.first==f[1];});
  if(g==glyphs.end())throw std::runtime_error("unknown glyph");
  c.entries.push_back({f[0],f[2],f[3],f[4],g->second});
 }
 if(input.bad()||!city||!zone||c.checked.empty()||c.zoneLimit>c.cityLimit)throw std::runtime_error("missing/invalid catalog metadata");
 const std::array<std::pair<const char*,Glyph>,8> required{{{"3.24",Glyph::Speed},{"3.25",Glyph::EndSpeed},{"2.5",Glyph::Stop},{"2.4",Glyph::Yield},{"2.1",Glyph::Priority},{"5.19.1",Glyph::CrossRight},{"5.19.2",Glyph::CrossLeft},{"6.16",Glyph::StopLine}}};
 for(auto [id,g]:required){const auto* e=c.find(id);if(!e||e->glyph!=g)throw std::runtime_error("missing or mismatched required sign");}
 return c;
}
const Layout& cityLayout(){
 static const Layout layout=[]{
  Layout l;
  auto sign=[&](const char* id,double x,double z,double nx,double nz){l.signs.push_back({id,{x,z},{nx,nz}});};
  sign("3.24",4.1,zoneStart,0,1); sign("3.25",4.1,zoneEnd,0,1);
  sign("3.24",-4.1,zoneEnd,0,-1); sign("3.25",-4.1,zoneStart,0,-1);
  // Zebra, unregulated; signs on both approaches.
  sign("5.19.1",4.1,-21,0,1);sign("5.19.2",-4.1,-17,0,1);
  sign("5.19.1",-4.1,-17,0,-1);sign("5.19.2",4.1,-21,0,-1);
  for(int i=0;i<10;++i)l.marks.push_back({{-3.15+.70*i,-19},.35,4});
  // A 7 m wide road, intersections at z=-48, z=0 and z=54. Stop lines 2 m before the junction.
  auto gate=[&](double x,double z,double nx,double nz,bool sig,bool main){
   l.gates.push_back({{x,z},{nx,nz},1.75,sig,main});
   l.marks.push_back({{x+nx*.2,z+nz*.2},nx==0?3.5:.4,nx==0?.4:3.5});
  };
  gate(1.75,-5.5,0,1,true,true);gate(-1.75,5.5,0,-1,true,true);
  gate(-5.5,-1.75,1,0,true,false);gate(5.5,1.75,-1,0,true,false);
  gate(1.75,48.5,0,1,false,true);gate(-1.75,59.5,0,-1,false,true);
  sign("2.5",4.1,48.5,0,1);sign("2.5",-4.1,59.5,0,-1);
  sign("2.1",-5.5,49.9,1,0);sign("2.1",5.5,58.1,-1,0);
  for(int z=-100;z<=100;z+=5){
   if(std::abs(z-equalJunctionZ)<7||std::abs(z)<7||std::abs(z-54)<7||(z>=-23&&z<=-15))continue;
   l.marks.push_back({{0,double(z)},.12,2.5});
  }
  for(double z:{equalJunctionZ,0.,54.})for(int x=-30;x<=30;x+=5)if(std::abs(x)>7)
   l.marks.push_back({{double(x),z},2.5,.12});
  return l;
 }();
 return layout;
}
World cityWorld(){
 std::vector<Obstacle> o;
 auto curb=[&](double x,double z,double w,double l){o.push_back({x,z,w,l,.15});};
 for(double x:{-3.6,3.6})for(auto [a,b]:std::array<std::pair<double,double>,4>{{{-102,equalJunctionZ-3.6},{equalJunctionZ+3.6,-3.6},{3.6,50.4},{57.6,102}}})
  curb(x,(a+b)/2,.2,b-a);
 for(double z:{equalJunctionZ-3.6,equalJunctionZ+3.6,-3.6,3.6,50.4,57.6})for(double side:{-1.,1.})curb(side*19.3,z,31.4,.2);
 for(double z:{-102.,102.})curb(0,z,7.4,.2);
 for(double z:{equalJunctionZ,0.,54.})for(double x:{-35.,35.})curb(x,z,.2,7.4);
 return World(std::move(o),false);
}
State citySpawn(){return {1.75,-85,0,0,0};}
int speedLimit(const Catalog& c,const State& s){
 const auto p=center(s);
 return std::abs(p.x)<=halfRoad+eps&&p.z>=zoneStart&&p.z<zoneEnd?c.zoneLimit:c.cityLimit;
}
Light lightAt(double time,bool mainAxis){
 if(!std::isfinite(time)||time<0)return Light::Red;
 const double t=std::fmod(time,48.);
 // 0–2 all-red, main red+yellow 2–4, green 4–21, yellow 21–24.
 // Cross 26–28 red+yellow, green 28–45, yellow 45–48.
 const double d=mainAxis?t:t-24;
 if(d>=2&&d<4)return Light::RedYellow;
 if(d>=4&&d<21)return Light::Green;
 if(d>=21&&d<24)return Light::Yellow;
 return Light::Red;
}
bool prohibiting(Light l){return l==Light::Red||l==Light::RedYellow;}
const char* ruleReference(Code c){
 switch(c){case Code::Speeding:return "10.1, 10.2 / 3.24";case Code::RedSignal:return "6.2, 6.13";case Code::YellowReview:return "6.2, 6.14";case Code::NoStop:return "2.5, 1.12";case Code::PedestrianYield:return "1.2, 14.1";case Code::PriorityYield:return "1.2, 13.9";case Code::RightYield:return "1.2, 13.11";case Code::CompletionYield:return "1.2, 13.8";}return "";
}
const char* description(Code c){
 switch(c){case Code::Speeding:return "Превышение скорости";case Code::RedSignal:return "Пересечение стоп-линии на запрещающий сигнал";case Code::YellowReview:return "Жёлтый сигнал: требуется оценка возможности остановки";case Code::NoStop:return "Проезд стоп-линии без остановки";case Code::PedestrianYield:return "Не уступил пешеходу (модель)";case Code::PriorityYield:return "Не уступил автомобилю на главной (модель)";case Code::RightYield:return "Не уступил автомобилю справа (модель)";case Code::CompletionYield:return "Не уступил завершающему проезд (модель)";}return "";
}
bool isViolation(Code c){return c!=Code::YellowReview;}
Monitor::Monitor(Catalog c):catalog_(std::move(c)),gates_(cityLayout().gates.size()){}
void Monitor::reset(){time_=0;events_.clear();speeding_=false;yieldLatched_={};yieldClear_={};total_=violations_=0;std::fill(gates_.begin(),gates_.end(),GateTracker{});}
void Monitor::record(Event e){
 ++total_;if(isViolation(e.code))++violations_;
 if(events_.size()>=maxEvents)events_.erase(events_.begin());
 events_.push_back(e);
}
void Monitor::advance(const State& old,const State& now,double dt,YieldEvidence evidence){
 if(!(std::isfinite(dt)&&dt>0&&dt<=.25&&finite(old)&&finite(now)))return;
 const double endTime=time_+dt,kmh=std::abs(now.speed)*3.6;const int lim=limit(now);
 const auto b=center(now);
 const bool above=kmh>lim+1e-4;
 if(above&&!speeding_)record({Code::Speeding,endTime,b,kmh,lim,std::numeric_limits<std::size_t>::max()});
 speeding_=above;
 const std::array<bool,4> conflicts{evidence.pedestrian,evidence.priority,evidence.right,evidence.completion};
 constexpr std::array<Code,4> codes{Code::PedestrianYield,Code::PriorityYield,Code::RightYield,Code::CompletionYield};
 for(std::size_t i=0;i<conflicts.size();++i){
  if(conflicts[i]){
   if(!yieldLatched_[i])record({codes[i],endTime,b,kmh,lim,std::numeric_limits<std::size_t>::max()});
   yieldLatched_[i]=true;yieldClear_[i]=0;
  }else if(yieldLatched_[i]){
   yieldClear_[i]+=dt;
   if(yieldClear_[i]>=.5)yieldLatched_[i]=false;
  }
 }
 const Point p=front(old),q=front(now);
 const auto& layout=cityLayout();
 for(std::size_t i=0;i<gates_.size();++i){
  const auto& g=layout.gates[i];auto& track=gates_[i];
  const double a=signedDistance(p,g),d=signedDistance(q,g);
  const bool approach=std::abs(lateral(q,g))<=g.halfWidth+eps && dot({std::sin(now.yaw),std::cos(now.yaw)},g.normal)>.85;
  // Reset on leaving approach or returning across the line. A stop far away does not count.
  if(d < -stopDistance || std::abs(lateral(q,g))>g.halfWidth+1 || d>12){track={};}
  if(approach&&d<=0&&a>0)track={};
  if(approach&&d>=-stopDistance&&d<=0&&std::abs(now.speed)<=stopSpeed)track.stopped=true;
  if(a<=0&&d>0&&approach&&!track.crossed){
   // Test actual interpolated crossing, rather than current frame only.
   const double f=-a/(d-a);const Point hit=lerp(p,q,f);
   if(std::abs(lateral(hit,g))<=g.halfWidth+eps){
    const double tm=time_+dt*f;
    if(g.signal){const auto l=lightAt(tm,g.mainAxis);
     if(prohibiting(l))record({Code::RedSignal,tm,hit,kmh,lim,i});
     else if(l==Light::Yellow)record({Code::YellowReview,tm,hit,kmh,lim,i});
    }else if(!track.stopped)record({Code::NoStop,tm,hit,kmh,lim,i});
    track.crossed=true;
   }
  }
 }
 time_=endTime;
}
}
