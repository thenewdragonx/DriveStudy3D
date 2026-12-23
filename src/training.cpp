#include "training.hpp"
#include "traffic.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <limits>
#include <sstream>
#include <iomanip>
#include <locale>
#include <istream>
#include <ostream>
namespace drive::training {
namespace {
constexpr double pi=std::numbers::pi;
constexpr double stopSpeed=.05, requiredHold=1., maxRollback=.30;
const std::array<Definition,10> plans{{
 {Exercise::Smooth,"smooth","Плавное движение","Плавно разгонитесь минимум до 10 км/ч, затем остановитесь всем кузовом в белом прямоугольнике на 1 с. Избегайте резкого торможения.",false,{0,-35,0,0,0},{0,-15,0,3.6,7.0,pi/12},90,10./3.6,0},
 {Exercise::PreciseStop,"precise_stop","Точная остановка","Разгонитесь минимум до 15 км/ч и остановитесь в коротком прямоугольнике, не пересекая его границы кузовом. Удерживайте неподвижность 1 с.",false,{0,-68,0,0,0},{0,-28,0,3.1,5.4,pi/15},90,15./3.6,0},
 {Exercise::Parallel,"parallel","Параллельная парковка","Справа между двумя автомобилями обозначено место. Заедьте задним ходом, выровняйте автомобиль вдоль бордюра и полностью остановитесь внутри места.",false,{3.4,23.15,0,0,0},{7,18,0,2.6,6.8,pi/18},150,0,2},
 {Exercise::ReverseBay,"reverse_bay","Парковка задним ходом под 90°","Справа между автомобилями находится поперечное место. Заедьте задним ходом, оставив перед автомобиля обращённым к дороге. Остановитесь на 1 с.",false,{1.8,-11.215,0,0,0},{7,-15,-pi/2,2.8,5.6,pi/18},150,0,2},
 {Exercise::Hill,"hill","Начало движения на подъёме","Сначала удерживайте тормоз или ручник не менее 0,8 с. Затем троньтесь вверх без отката более 0,30 м и остановитесь в обозначенном месте.",false,{0,48,0,0,0},{0,54.5,0,3.6,5.8,pi/12},75,0,0},
 {Exercise::City,"city_route","Городской маршрут: светофор и STOP","Езжайте прямо по правой полосе. Соблюдайте ограничение, светофор и обязательную остановку STOP. После перекрёстка со знаком STOP остановитесь в белой зоне.",true,{1.75,-85,0,0,0},{1.75,78,0,3.2,6.4,pi/15},180,0,0},
 {Exercise::Pedestrian,"pedestrian","Уступить пешеходу","Подъедьте к зебре, остановитесь в пределах 4 м до неё во время перехода пешехода. Пропустите его полностью, затем пересеките зебру и остановитесь в белой зоне.",true,{1.75,-32,0,0,0},{1.75,-10.5,0,3.2,5.4,pi/15},90,0,0},
 {Exercise::Priority,"priority","Уступить на перекрёстке","Остановитесь перед STOP во время приближения автомобиля по главной дороге. Пропустите автомобиль, затем проедьте прямо и остановитесь в белой зоне.",true,{1.75,38,0,0,0},{1.75,68,0,3.2,6.4,pi/15},90,0,0},
 {Exercise::Right,"right_priority","Помеха справа","Подъедьте к равнозначному перекрёстку. В учебном упражнении остановитесь и пропустите автомобиль справа. Затем проедьте прямо и остановитесь в белой зоне.",true,{1.75,-61,0,0,0},{1.75,-35,0,3.2,6.4,pi/15},90,0,0},
 {Exercise::Completion,"completion","Завершение проезда перекрёстка","Остановитесь до стоп-линии. Когда загорится зелёный, дождитесь, пока автомобиль закончит проезд. Затем проедьте прямо на разрешающий сигнал и остановитесь в белой зоне.",true,{1.75,-14.5,0,0,0},{1.75,15,0,3.2,6.4,pi/15},90,0,0}
}};
bool finite(const State& s){return std::isfinite(s.x)&&std::isfinite(s.z)&&std::isfinite(s.yaw)&&std::isfinite(s.speed)&&std::isfinite(s.acceleration);}
double projected(const State& s,const State& origin){return (s.x-origin.x)*std::sin(origin.yaw)+(s.z-origin.z)*std::cos(origin.yaw);}
bool crossesGate(const State& a,const State& b,const traffic::Gate& g){
    auto front=[](const State& s){return traffic::Point{s.x+3.5*std::sin(s.yaw),s.z+3.5*std::cos(s.yaw)};};
    auto p=front(a),q=front(b);
    auto distance=[&](traffic::Point v){return (v.x-g.point.x)*g.normal.x+(v.z-g.point.z)*g.normal.z;};
    const double d0=distance(p),d1=distance(q);
    if(!(d0<=0&&d1>0&&std::sin(b.yaw)*g.normal.x+std::cos(b.yaw)*g.normal.z>.85))return false;
    const double f=-d0/(d1-d0),x=p.x+(q.x-p.x)*f,z=p.z+(q.z-p.z)*f;
    return std::abs((x-g.point.x)*g.normal.z-(z-g.point.z)*g.normal.x)<=g.halfWidth+1e-6;
}
unsigned capped(unsigned v){return std::min(v,1000u);}
}
const std::array<Definition,10>& definitions(){return plans;}
const Definition& definition(Exercise id){
    for(const auto& d:plans)if(d.exercise==id)return d;
    throw std::invalid_argument("unknown exercise");
}
const Definition* findDefinition(const std::string& id){for(const auto& d:plans)if(id==d.id)return &d;return nullptr;}
ambient::Scenario trafficScenario(Exercise exercise){
 if(exercise==Exercise::Pedestrian)return ambient::Scenario::Pedestrian;
 if(exercise==Exercise::Priority)return ambient::Scenario::Priority;
 if(exercise==Exercise::Right)return ambient::Scenario::Right;
 if(exercise==Exercise::Completion)return ambient::Scenario::Completion;
 return ambient::Scenario::None;
}
World exerciseWorld(Exercise exercise){
    if(definition(exercise).city)return traffic::cityWorld();
    auto w=trainingWorld();
    if(exercise!=Exercise::ReverseBay)return w;
    auto objects=w.objects();
    // Соседние машины поперёк дороги, препятствия совпадают с графикой.
    objects.push_back({7,-19,4.4,1.8,1.5});objects.push_back({7,-11,4.4,1.8,1.5});
    return World(std::move(objects));
}
double angleError(const Goal& g,const State& s){return std::abs(std::remainder(s.yaw-g.yaw,2*pi));}
double goalDistance(const Goal& g,const State& s){
    return std::hypot(s.x+1.3*std::sin(s.yaw)-g.x,s.z+1.3*std::cos(s.yaw)-g.z);
}
bool inside(const Goal& g,const State& s){
    if(!finite(s)||angleError(g,s)>g.yawTolerance+1e-9)return false;
    const double fx=std::sin(s.yaw),fz=std::cos(s.yaw),gx=std::sin(g.yaw),gz=std::cos(g.yaw);
    for(double x:{-.9,.9})for(double z:{-.9,3.5}){
        double dx=s.x+fz*x+fx*z-g.x,dz=s.z-fx*x+fz*z-g.z;
        if(std::abs(dx*gz-dz*gx)>g.width/2+1e-9||std::abs(dx*gx+dz*gz)>g.length/2+1e-9)return false;
    }
    return true;
}
const char* modeName(Mode m){return m==Mode::Exam?"Экзамен":"Обучение";}
const char* outcomeName(Outcome o){
    switch(o){case Outcome::Running:return "В процессе";case Outcome::Passed:return "Зачтено";case Outcome::Failed:return "Не зачтено";case Outcome::Aborted:return "Прервано";}return "";
}
const char* finishName(Finish f){
    switch(f){case Finish::None:return "";case Finish::Goal:return "Остановка в цели";case Finish::Timeout:return "Время истекло";case Finish::Cancelled:return "Прервано водителем";}return "";
}
int score(const Record& r){
    const auto& m=r.metrics;
    double penalty=25.*capped(m.contacts)+5.*capped(m.harsh)+25.*std::min<std::uint64_t>(m.violations,1000);
    if(r.exercise==Exercise::Hill&&m.rollback>maxRollback+1e-6)penalty+=30;
    return int(std::clamp(100.-penalty,0.,100.));
}
Session::Session(Exercise id,Mode mode){const auto& d=definition(id);record_.exercise=id;record_.mode=mode;record_.metrics.finalDistance=goalDistance(d.goal,d.start);record_.metrics.finalAngle=angleError(d.goal,d.start);}
bool Session::requirementsMet() const{
    const auto& d=plan();const auto& m=record_.metrics;
    if(m.peakSpeed+1e-6<d.minimumSpeed||m.reverseDistance+1e-6<d.minimumReverse)return false;
    if(d.exercise==Exercise::Hill&&(!m.hillHeld||m.rollback>maxRollback+1e-6))return false;
    if((d.exercise==Exercise::City||trafficScenario(d.exercise)!=ambient::Scenario::None)&&m.routeStage<2)return false;
    return true;
}
void Session::conclude(Finish why){
    record_.score=score(record_);record_.finish=why;
    if(why==Finish::Cancelled){record_.outcome=Outcome::Aborted;return;}
    const auto& m=record_.metrics;
    record_.outcome=why==Finish::Goal&&requirementsMet()&&m.contacts==0&&m.violations==0&&record_.score>=70?Outcome::Passed:Outcome::Failed;
}
void Session::abort(){if(running())conclude(Finish::Cancelled);}
void Session::advance(const State& old,const State& now,const Input& input,bool contact,
                      std::uint64_t violations,std::uint64_t reviews,double dt,unsigned encounterStage){
    if(!running()||!finite(old)||!finite(now)||!std::isfinite(dt)||dt<=0||dt>.25)return;
    auto& m=record_.metrics;const auto& d=plan();m.elapsed+=dt;
    double distance=std::hypot(now.x-old.x,now.z-old.z);m.distance+=distance;
    if(input.gear<0&&(old.speed<-.001||now.speed<-.001))m.reverseDistance+=distance;
    m.peakSpeed=std::max(m.peakSpeed,std::abs(now.speed));
    if(contact){
        if(!contactLatched_){++m.contacts;contactLatched_=true;}
        noContact_=0;
    }else{
        noContact_+=dt;
        if(noContact_>=.30)contactLatched_=false;
    }
    bool harsh=!contact&&(now.acceleration>3.2||now.acceleration< -4.5);
    if(harsh){
        harshTime_+=dt;
        if(harshTime_>=.20&&!harshLatched_){++m.harsh;harshLatched_=true;}
    }else{harshTime_=0;harshLatched_=false;}
    // Правила передаются из монитора 0.6.0; предупреждения не штрафуются.
    m.violations=std::max(m.violations,violations);m.reviews=std::max(m.reviews,reviews);
    if(d.exercise==Exercise::Hill){
        const double p=projected(now,d.start);maxProgress_=std::max(maxProgress_,p);m.rollback=std::max(m.rollback,maxProgress_-p);
        if(!m.hillHeld&&maxProgress_<.5&&std::abs(p)<.3&&std::abs(now.speed)<=stopSpeed&&(input.brake>.1||input.handbrake)){
            hillHold_+=dt;
            if(hillHold_+.000001>=.8)m.hillHeld=true;
        }else if(!m.hillHeld)hillHold_=0;
    }
    if(d.exercise==Exercise::City&&m.routeStage<2){
        const auto& gates=traffic::cityLayout().gates;
        if(crossesGate(old,now,gates[m.routeStage==0?0:4]))++m.routeStage;
    }
    if(trafficScenario(d.exercise)!=ambient::Scenario::None)m.routeStage=std::max(m.routeStage,std::min(encounterStage,2u));
    m.finalDistance=goalDistance(d.goal,now);m.finalAngle=angleError(d.goal,now);
    if(inside(d.goal,now)&&std::abs(now.speed)<=stopSpeed)m.goalHold+=dt;else m.goalHold=0;
    record_.score=score(record_);
    if(m.elapsed>d.maxSeconds+1e-6){m.elapsed=d.maxSeconds;conclude(Finish::Timeout);}
    else if(m.goalHold+1e-6>=requiredHold)conclude(Finish::Goal);
    else if(m.elapsed+1e-6>=d.maxSeconds){m.elapsed=d.maxSeconds;conclude(Finish::Timeout);}
}

namespace {
bool valid(const Record& r){
    const auto& m=r.metrics;
    if(int(r.mode)<0||int(r.mode)>1||int(r.outcome)<1||int(r.outcome)>3||int(r.finish)<1||int(r.finish)>3||r.timestamp<0||r.timestamp>253402300799LL||r.score!=score(r))return false;
    if(r.outcome==Outcome::Aborted&&r.finish!=Finish::Cancelled)return false;
    if(r.outcome!=Outcome::Aborted&&r.finish==Finish::Cancelled)return false;
    if(r.outcome==Outcome::Passed&&(r.finish!=Finish::Goal||m.contacts||m.violations||r.score<70))return false;
    if(r.finish==Finish::Timeout&&r.outcome!=Outcome::Failed)return false;
    for(double v:{m.elapsed,m.distance,m.reverseDistance,m.peakSpeed,m.rollback,m.goalHold,m.finalDistance,m.finalAngle})if(!std::isfinite(v)||v<0)return false;
    const auto& d=definition(r.exercise);
    if(m.elapsed>d.maxSeconds+.01||m.reverseDistance>m.distance+.001||m.goalHold>m.elapsed+.001||m.routeStage>2||m.finalAngle>pi+1e-6)return false;
    if(m.contacts>10000||m.harsh>10000||m.violations>100000||m.reviews>100000)return false;
    if(r.outcome==Outcome::Passed&&(m.goalHold+.001<requiredHold||m.finalAngle>d.goal.yawTolerance+1e-6||
        m.peakSpeed+1e-6<d.minimumSpeed||m.reverseDistance+1e-6<d.minimumReverse||
        (r.exercise==Exercise::Hill&&(!m.hillHeld||m.rollback>maxRollback+1e-6))||
        ((r.exercise==Exercise::City||trafficScenario(r.exercise)!=ambient::Scenario::None)&&m.routeStage<2)))return false;
    return true;
}
}
void appendHistory(std::vector<Record>& history,Record r){
    if(!valid(r))throw std::runtime_error("invalid completed record");
    if(history.size()>=historyCapacity)history.erase(history.begin(),history.begin()+static_cast<std::ptrdiff_t>(history.size()-historyCapacity+1));
    history.push_back(std::move(r));
}
void writeHistory(std::ostream& out,const std::vector<Record>& history){
    if(history.size()>historyCapacity)throw std::runtime_error("history capacity");
    std::ostringstream text;text.imbue(std::locale::classic());text<<std::setprecision(17)<<"DriveStudy3D-history-v1\n";
    for(const auto& r:history){
        if(!valid(r))throw std::runtime_error("invalid record");
        const auto& m=r.metrics;
        text<<r.timestamp<<'\t'<<definition(r.exercise).id<<'\t'<<int(r.mode)<<'\t'<<int(r.outcome)<<'\t'<<int(r.finish)<<'\t'<<r.score
            <<'\t'<<m.elapsed<<'\t'<<m.distance<<'\t'<<m.reverseDistance<<'\t'<<m.peakSpeed<<'\t'<<m.rollback<<'\t'<<m.goalHold<<'\t'<<m.finalDistance<<'\t'<<m.finalAngle
            <<'\t'<<m.contacts<<'\t'<<m.harsh<<'\t'<<m.violations<<'\t'<<m.reviews<<'\t'<<int(m.hillHeld)<<'\t'<<m.routeStage<<'\n';
    }
    out<<text.str();if(!out)throw std::runtime_error("history write error");
}
std::vector<Record> readHistory(std::istream& in){
    std::string line;if(!std::getline(in,line))throw std::runtime_error("history header");
    if(!line.empty()&&line.back()=='\r')line.pop_back();
    if(line!="DriveStudy3D-history-v1")throw std::runtime_error("history version");
    std::vector<Record> result;
    while(std::getline(in,line)){
        if(!line.empty()&&line.back()=='\r')line.pop_back();
        if(line.empty()||line.size()>512||result.size()>=historyCapacity)throw std::runtime_error("history row size");
        Record r;auto& m=r.metrics;std::string id;int mode=0,outcome=0,finish=0,held=0;
        std::istringstream row(line);row.imbue(std::locale::classic());
        if(!(row>>r.timestamp>>id>>mode>>outcome>>finish>>r.score>>m.elapsed>>m.distance>>m.reverseDistance>>m.peakSpeed>>m.rollback>>m.goalHold>>m.finalDistance>>m.finalAngle
             >>m.contacts>>m.harsh>>m.violations>>m.reviews>>held>>m.routeStage))throw std::runtime_error("history syntax");
        std::string extra;if(row>>extra)throw std::runtime_error("history extra field");
        const auto* d=findDefinition(id);
        if(!d||mode<0||mode>1||outcome<1||outcome>3||finish<1||finish>3||held<0||held>1)throw std::runtime_error("history enum");
        r.exercise=d->exercise;r.mode=static_cast<Mode>(mode);r.outcome=static_cast<Outcome>(outcome);r.finish=static_cast<Finish>(finish);m.hillHeld=held!=0;
        if(!valid(r))throw std::runtime_error("history invalid metrics");
        result.push_back(r);
    }
    if(in.bad()||(!in.eof()&&in.fail()))throw std::runtime_error("history read error");
    return result;
}
}
