#pragma once
#include "world.hpp"
#include "ambient.hpp"
#include <cstdint>
#include <array>
#include <string>
#include <vector>
#include <iosfwd>

namespace drive::training {
enum class Exercise { Smooth, PreciseStop, Parallel, ReverseBay, Hill, City, Pedestrian, Priority, Right, Completion };
enum class Mode { Practice, Exam };
enum class Outcome { Running, Passed, Failed, Aborted };
enum class Finish { None, Goal, Timeout, Cancelled };
struct Goal {
    double x,z,yaw,width,length,yawTolerance;
};
struct Definition {
    Exercise exercise;
    const char* id;
    const char* title;
    const char* instructions;
    bool city;
    State start;
    Goal goal;
    double maxSeconds;
    double minimumSpeed; // m/s, peak over attempt
    double minimumReverse; // m
};
const std::array<Definition,10>& definitions();
const Definition& definition(Exercise id);
const Definition* findDefinition(const std::string& id);
World exerciseWorld(Exercise exercise);
ambient::Scenario trafficScenario(Exercise exercise);
bool inside(const Goal& goal,const State& state);
double goalDistance(const Goal& goal,const State& state);
double angleError(const Goal& goal,const State& state);
const char* modeName(Mode mode);
const char* outcomeName(Outcome outcome);
const char* finishName(Finish finish);

struct Metrics {
    double elapsed=0,distance=0,reverseDistance=0,peakSpeed=0,rollback=0,goalHold=0,finalDistance=0,finalAngle=0;
    unsigned contacts=0,harsh=0;
    std::uint64_t violations=0,reviews=0;
    bool hillHeld=false;
    unsigned routeStage=0;
};
struct Record {
    Exercise exercise=Exercise::Smooth;
    Mode mode=Mode::Practice;
    Outcome outcome=Outcome::Running;
    Finish finish=Finish::None;
    Metrics metrics;
    int score=100;
    std::int64_t timestamp=0; // UTC Unix seconds, set by persistence adapter
};
class Session {
    Record record_;
    double noContact_=1, harshTime_=0, hillHold_=0,maxProgress_=0;
    bool contactLatched_=false,harshLatched_=false;
    void conclude(Finish why);
public:
    Session(Exercise exercise,Mode mode);
    const Record& record() const {return record_;}
    bool running() const {return record_.outcome==Outcome::Running;}
    const Definition& plan() const {return definition(record_.exercise);}
    void advance(const State& previous,const State& now,const Input& input,bool contact,
                 std::uint64_t violations,std::uint64_t reviews,double dt,unsigned encounterStage=0);
    void abort();
    bool requirementsMet() const;
};
int score(const Record& record);
constexpr std::size_t historyCapacity=500;
void appendHistory(std::vector<Record>& history,Record record);
void writeHistory(std::ostream& out,const std::vector<Record>& history);
std::vector<Record> readHistory(std::istream& in);
}
