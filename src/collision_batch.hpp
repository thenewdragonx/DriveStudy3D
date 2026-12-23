#pragma once
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>
namespace drive::batch {
// Ориентированный прямоугольник в XZ, ортонормированный вектор вперёд.
struct Box { double x,z,fx,fz,halfWidth,halfLength; };
struct Query { Box a,b; };
enum class Mode { Auto, Cpu, Cuda };
enum class Used { Cpu, Cuda };
Box box(double x,double z,double yaw,double width,double length);
bool overlaps(const Query& q);
Mode environmentMode();
inline constexpr std::size_t defaultAutoThreshold=512;
inline constexpr std::size_t maxAutoThreshold=1u<<20;
std::size_t parseThreshold(const char* text);
std::size_t environmentThreshold();
struct Stats {
 std::uint64_t cpuBatches=0,cudaBatches=0,cpuQueries=0,cudaQueries=0,emptyBatches=0,fallbacks=0;
};
class Backend {
 Mode mode_;
 std::size_t threshold_;
 Stats stats_;
 Used used_=Used::Cpu;
 void* context_=nullptr;
 bool failed_=false;
 std::string diagnostic_,device_;
public:
 static constexpr std::size_t autoThreshold=defaultAutoThreshold;
 explicit Backend(Mode mode=Mode::Auto,std::size_t threshold=environmentThreshold()):
  mode_(mode),threshold_(threshold>=1&&threshold<=maxAutoThreshold?threshold:defaultAutoThreshold){}
 ~Backend();
 Backend(const Backend&)=delete;
 Backend& operator=(const Backend&)=delete;
 // CUDA применяет тот же SAT. При любой ошибке весь пакет пересчитывается CPU.
 void evaluate(std::span<const Query> queries,std::vector<std::uint8_t>& result);
 Used lastUsed() const{return used_;}
 Mode mode() const{return mode_;}
 std::size_t threshold() const{return threshold_;}
 const Stats& stats() const{return stats_;}
 void resetStats(){stats_={};}
 const std::string& diagnostic()const{return diagnostic_;}
 const std::string& deviceName()const{return device_;}
 static bool compiled();
};
}
