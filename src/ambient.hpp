#pragma once
#include "collision_batch.hpp"
#include "world.hpp"
#include "traffic.hpp"
#include <array>
namespace drive::ambient {
enum class Kind { Car, Pedestrian };
enum class Scenario { None, Free, Pedestrian, Priority, Right, Completion };
inline constexpr std::size_t pedestrianIndex=4,priorityIndex=5,rightIndex=6,completionIndex=3,actorCapacity=7;
struct Actor {
 Kind kind=Kind::Car;
 double x=0,z=0,yaw=0,speed=0; // центр
 bool stoppedAtSign=false;
 double wait=0;
 bool active=true;
};
batch::Box bounds(const Actor& actor);
batch::Box bounds(const State& s);
class Traffic {
 std::array<Actor,actorCapacity> actors_{};
 Scenario scenario_=Scenario::Free;
 traffic::YieldEvidence evidence_{};
 bool encounterStarted_=false,encounterCleared_=false,yielded_=false,earlyEntry_=false;
 unsigned stage_=0;
 batch::Backend backend_;
 std::vector<batch::Query> queries_;
 std::vector<std::uint8_t> hits_;
 std::vector<std::size_t> queryActors_;
 bool playerContact(const State& old,const State& next,double time);
 void advance(const State& player,double time);
 void updateProgress(const State& player,double time);
 void markVehicleConflict(std::size_t i,const State& player,double time);
public:
 explicit Traffic(batch::Mode mode=batch::environmentMode()):backend_(mode){reset();}
 void reset(Scenario scenario=Scenario::Free);
 Scenario scenario()const{return scenario_;}
 traffic::YieldEvidence evidence()const{return evidence_;}
 unsigned stage()const{return stage_;}
 bool readyToProceed()const{return yielded_&&encounterCleared_&&!earlyEntry_;}
 bool encounterFailed()const{return earlyEntry_||(encounterCleared_&&!yielded_);}
 bool step(const World& world,Vehicle& car,Input input,double time);
 const auto& actors()const{return actors_;}
 bool crossingOccupied()const;
 bool pedestrianWarning(const State& s)const;
 const batch::Backend& backend()const{return backend_;}
};
}
