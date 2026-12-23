#pragma once
#include <array>
#include <algorithm>
#include <cstddef>
#include <type_traits>
#include <vector>
namespace drive::render {
// Формат GPU: столбцы матрицы модели (OpenGL column-major) + RGB.
// Матрица отражения камеры задаётся отдельно в VP.
struct Instance {
 std::array<float,16> model{};
 std::array<float,3> color{};
};
static_assert(std::is_standard_layout_v<Instance>);
static_assert(sizeof(Instance)==19*sizeof(float));
static_assert(offsetof(Instance,color)==16*sizeof(float));
inline Instance instance(const float* matrix,float r,float g,float b){
 Instance out;std::copy_n(matrix,16,out.model.begin());out.color={r,g,b};return out;
}
enum class Group : std::size_t { WorldBoxes, Lenses, Cabin, Exterior, Count };
struct Frame {
 std::array<std::vector<Instance>,static_cast<std::size_t>(Group::Count)> groups;
 auto& get(Group g){return groups[static_cast<std::size_t>(g)];}
 const auto& get(Group g)const{return groups[static_cast<std::size_t>(g)];}
 void clear(){for(auto& group:groups)group.clear();}
};
// Один world draw + непустые динамические группы; камера выбирает салон или кузов.
// Используется одинаково основной камерой и зеркалами.
inline std::array<Group,3> visibleGroups(bool cabin,bool exterior){
 return {Group::WorldBoxes,Group::Lenses,cabin?Group::Cabin:exterior?Group::Exterior:Group::Count};
}
inline constexpr char vertexShader[]=
 "layout(location=0) in vec3 p; layout(location=1) in vec3 shade;"
 "layout(location=2) in mat4 model; layout(location=6) in vec3 tint;"
 "uniform mat4 vp; uniform bool instanced; out vec3 vColor;"
 "void main(){"
 "gl_Position=vp*(instanced?model*vec4(p,1.0):vec4(p,1.0));"
 "vColor=instanced?shade*tint:shade;}";
inline constexpr char fragmentShader[]=
 "in vec3 vColor; out vec4 frag; void main(){frag=vec4(vColor,1.0);}";
}
