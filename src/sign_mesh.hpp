#pragma once
#include "traffic.hpp"
#include <vector>
namespace drive::traffic {
struct Vertex2 { float x,y,r,g,b; };
// Coordinates centered on sign, Y up; geometry only (no fonts or textures).
std::vector<Vertex2> signMesh(Glyph glyph,int speed);
}
