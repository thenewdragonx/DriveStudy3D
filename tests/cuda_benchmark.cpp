#include "collision_batch.hpp"
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <random>
#include <string_view>
#include <vector>
using namespace drive::batch;
struct Timing {double median=0,p95=0;};
Timing measure(Backend& backend,const std::vector<Query>& q,std::vector<std::uint8_t>& out){
 const int repeats=q.size()<=1024?16:q.size()<=16384?4:1;
 std::vector<double> samples;samples.reserve(31);
 for(int i=0;i<31;++i){
  const auto begin=std::chrono::steady_clock::now();
  for(int j=0;j<repeats;++j)backend.evaluate(q,out);
  samples.push_back(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count()/repeats);
 }
 std::sort(samples.begin(),samples.end());
 return {samples[15],samples[29]};
}
int main(int argc,char** argv){
 bool cpuOnly=false,requireGpu=false;
 for(int i=1;i<argc;++i){
  const std::string_view arg=argv[i];
  if(arg=="--cpu-only")cpuOnly=true;
  else if(arg=="--require-gpu")requireGpu=true;
  else{std::cerr<<"usage: cuda_benchmark [--cpu-only | --require-gpu]\n";return 1;}
 }
 if(cpuOnly&&requireGpu)return 1;
 std::mt19937 rng(615);std::uniform_real_distribution<double> d(-5,5);
 Backend cpu(Mode::Cpu),gpu(Mode::Cuda);std::vector<std::uint8_t> a,b;
 bool gpuAvailable=!cpuOnly,identified=false;
 std::size_t previousWin=0,recommended=0;
 std::cout<<"queries,cpu_median_us,cpu_p95_us,cuda_median_us,cuda_p95_us,speedup,status\n"<<std::fixed<<std::setprecision(3);
 for(std::size_t n:{32,128,256,512,1024,2048,4096,16384,65536,262144,524288}){
  std::vector<Query> q;q.reserve(n);
  for(std::size_t i=0;i<n;++i)q.push_back({box(0,0,d(rng),1.8,4.4),box(d(rng),d(rng),d(rng),1.8,4.4)});
  cpu.evaluate(q,a);const auto c=measure(cpu,q,a);
  std::cout<<n<<','<<c.median<<','<<c.p95;
  if(gpuAvailable){
   gpu.evaluate(q,b);
   if(a!=b){std::cerr<<"\nCPU/CUDA result mismatch at "<<n<<"\n";return 1;}
   if(gpu.lastUsed()==Used::Cuda){
    if(!identified){std::cerr<<"GPU: "<<gpu.deviceName()<<"\n";identified=true;}
    const auto g=measure(gpu,q,b);
    if(a!=b){std::cerr<<"\nCPU/CUDA result mismatch at "<<n<<"\n";return 1;}
    if(gpu.lastUsed()==Used::Cuda){
     const double speedup=c.median/g.median;
     std::cout<<','<<g.median<<','<<g.p95<<','<<speedup<<",ok\n";
     // Два соседних размера с устойчивым преимуществом не менее 15%.
     const bool win=speedup>=1.15&&c.p95>=1.15*g.p95;
     if(win&&previousWin&&!recommended)recommended=previousWin;
     previousWin=win?n:0;
     continue;
    }
   }
   std::cerr<<"CUDA unavailable/interrupted: "<<gpu.diagnostic()<<"\n";gpuAvailable=false;
  }
  std::cout<<",,,,"<<(cpuOnly?"cpu_only":"gpu_unavailable")<<"\n";
 }
 if(!gpuAvailable){std::cerr<<"Threshold: not measured\n";return requireGpu?2:0;}
 if(recommended)std::cerr<<"Suggested experimental DRIVESTUDY_CUDA_THRESHOLD="<<recommended<<"\n";
 else std::cerr<<"No sustained CUDA speedup on tested sizes; use CPU or keep measuring.\n";
 return 0;
}
