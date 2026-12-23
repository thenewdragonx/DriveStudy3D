#include "collision_sat.hpp"
#include <cmath>
#include <charconv>
#include <cstdlib>
#include <string_view>
namespace drive::batch {
#ifdef DRIVE_HAS_CUDA
bool cudaEvaluate(void*& context,const Query* queries,std::size_t n,std::uint8_t* result,std::string& error,std::string& device);
void cudaDestroy(void* context);
#endif
Box box(double x,double z,double yaw,double width,double length){return {x,z,std::sin(yaw),std::cos(yaw),width/2,length/2};}
bool overlaps(const Query& q){return detail::sat(q);}
Mode environmentMode(){
 const char* value=std::getenv("DRIVESTUDY_BACKEND");
 if(value){if(std::string_view(value)=="cpu")return Mode::Cpu;if(std::string_view(value)=="cuda")return Mode::Cuda;}
 return Mode::Auto;
}
std::size_t parseThreshold(const char* text){
 if(!text||!*text)return defaultAutoThreshold;
 const std::string_view value(text);
 std::size_t parsed=0;
 const auto r=std::from_chars(value.data(),value.data()+value.size(),parsed);
 return r.ec==std::errc{}&&r.ptr==value.data()+value.size()&&parsed>=1&&parsed<=maxAutoThreshold?parsed:defaultAutoThreshold;
}
std::size_t environmentThreshold(){return parseThreshold(std::getenv("DRIVESTUDY_CUDA_THRESHOLD"));}
Backend::~Backend(){
#ifdef DRIVE_HAS_CUDA
 cudaDestroy(context_);
#endif
}
bool Backend::compiled(){
#ifdef DRIVE_HAS_CUDA
 return true;
#else
 return false;
#endif
}
void Backend::evaluate(std::span<const Query> q,std::vector<std::uint8_t>& out){
 out.resize(q.size());used_=Used::Cpu;
 if(q.empty()){++stats_.emptyBatches;return;}
 const bool tryDevice=mode_==Mode::Cuda||(mode_==Mode::Auto&&q.size()>=threshold_);
 if(tryDevice&&!failed_){
#ifdef DRIVE_HAS_CUDA
  if(cudaEvaluate(context_,q.data(),q.size(),out.data(),diagnostic_,device_)){used_=Used::Cuda;++stats_.cudaBatches;stats_.cudaQueries+=q.size();return;}
  cudaDestroy(context_);context_=nullptr;
#else
  diagnostic_="CUDA backend not compiled";
#endif
  failed_=true;++stats_.fallbacks;
 }
 ++stats_.cpuBatches;stats_.cpuQueries+=q.size();
 for(std::size_t i=0;i<q.size();++i)out[i]=std::uint8_t(detail::sat(q[i]));
}
}
