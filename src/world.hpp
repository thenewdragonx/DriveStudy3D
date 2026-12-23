#pragma once
#include "vehicle.hpp"
#include <vector>
#include <map>
#include <utility>
namespace drive {
struct Obstacle { double x,z,width,length,height; };
// Координаты физического мира; начало автомобиля — задняя ось.
class World {
 std::vector<Obstacle> objects_;
 bool ramp_=true;
 std::map<std::pair<int,int>,std::vector<unsigned>> cells_;
public:
 explicit World(std::vector<Obstacle> objects,bool ramp=true);
 const auto& objects() const { return objects_; }
 bool collides(const State& s) const;
 double slope(const State& s) const;
 double elevation(double z) const;
 bool step(Vehicle& car, Input input) const;
};
World trainingWorld();
}
