#pragma once
#include "vehicle.hpp"
#include "world.hpp"
#include <array>
#include <cstdint>
#include <istream>
#include <string>
#include <vector>
namespace drive::traffic {
enum class Glyph { Speed, EndSpeed, Stop, Yield, Priority, CrossRight, CrossLeft, StopLine };
struct Entry { std::string id,title,reference,note; Glyph glyph; };
struct Catalog { std::string checked; int cityLimit=60,zoneLimit=40; std::vector<Entry> entries; const Entry* find(const std::string& id) const; };
Catalog loadCatalog(std::istream& input);
struct Point { double x=0,z=0; };
struct Sign { std::string id; Point position; Point normal; }; // normal points in approach travel direction
struct Gate { Point point,normal; double halfWidth; bool signal; bool mainAxis; };
struct Mark { Point center; double width,length; };
struct Layout {
 std::vector<Sign> signs; std::vector<Gate> gates; std::vector<Mark> marks;
};
inline constexpr double equalJunctionZ=-48.;
const Layout& cityLayout();
World cityWorld();
State citySpawn();
int speedLimit(const Catalog&,const State&);
enum class Light { Red, RedYellow, Green, Yellow };
Light lightAt(double time,bool mainAxis);
bool prohibiting(Light light);
enum class Code { Speeding, RedSignal, YellowReview, NoStop, PedestrianYield, PriorityYield, RightYield, CompletionYield };
// Доказательства условного нарушения в модели, а не юридическое решение.
struct YieldEvidence { bool pedestrian=false, priority=false, right=false, completion=false; };
struct Event { Code code; double time; Point position; double speedKmh; int limit; std::size_t gate; };
const char* ruleReference(Code code);
const char* description(Code code);
bool isViolation(Code code);

class Monitor {
 struct GateTracker { bool stopped=false, crossed=false; };
 Catalog catalog_;
 std::vector<GateTracker> gates_;
 std::vector<Event> events_;
 double time_=0;
 bool speeding_=false;
 std::array<bool,4> yieldLatched_{};
 std::array<double,4> yieldClear_{};
 std::uint64_t total_=0,violations_=0;
 void record(Event event);
public:
 explicit Monitor(Catalog catalog);
 void reset();
 void advance(const State& previous,const State& current,double dt,YieldEvidence evidence={});
 double time() const { return time_; }
 int limit(const State& state) const { return speedLimit(catalog_,state); }
 const Catalog& catalog() const {return catalog_;}
 const std::vector<Event>& events() const {return events_;}
 std::uint64_t total() const {return total_;}
 std::uint64_t violations() const {return violations_;}
};
}
