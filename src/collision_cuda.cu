#include "collision_sat.hpp"
#include <cuda_runtime.h>
#include <algorithm>
#include <limits>
#include <new>
namespace drive::batch {
namespace {
struct Buffers { Query* queries=nullptr; std::uint8_t* result=nullptr; std::size_t capacity=0; };
__global__ void checkKernel(const Query* q,std::uint8_t* out,std::size_t n){
 const auto i=std::size_t(blockIdx.x)*blockDim.x+threadIdx.x;
 if(i<n)out[i]=std::uint8_t(detail::sat(q[i]));
}
bool ok(cudaError_t e,std::string& message,const char* operation){
 if(e==cudaSuccess)return true;
 message=std::string(operation)+": "+cudaGetErrorString(e);return false;
}
}
void cudaDestroy(void* ptr){
 auto* b=static_cast<Buffers*>(ptr);if(!b)return;
 if(b->queries)cudaFree(b->queries);if(b->result)cudaFree(b->result);delete b;
}
bool cudaEvaluate(void*& ptr,const Query* q,std::size_t n,std::uint8_t* out,std::string& message,std::string& device){
 // Ограничение размера пакета защищает от переполнения и чрезмерного выделения.
 // Около 25 МиБ для запросов + 256 КиБ для результатов.
 constexpr std::size_t maxChunk=1u<<18;
 const std::size_t chunk=std::min(n,maxChunk);
 if(!ptr){
  int count=0;
  if(!ok(cudaGetDeviceCount(&count),message,"cudaGetDeviceCount"))return false;
  if(count<1){message="No CUDA device";return false;}
  int index=0;cudaDeviceProp prop{};
  if(!ok(cudaGetDevice(&index),message,"cudaGetDevice")||
     !ok(cudaGetDeviceProperties(&prop,index),message,"cudaGetDeviceProperties"))return false;
  device=prop.name;
  ptr=new(std::nothrow) Buffers;if(!ptr){message="CUDA buffer allocation failed";return false;}
 }
 auto& b=*static_cast<Buffers*>(ptr);
 if(chunk>b.capacity){
  if(b.queries){cudaFree(b.queries);b.queries=nullptr;}
  if(b.result){cudaFree(b.result);b.result=nullptr;}
  b.capacity=0;
  std::size_t cap=512;while(cap<chunk)cap*=2;
  if(!ok(cudaMalloc(reinterpret_cast<void**>(&b.queries),cap*sizeof(Query)),message,"cudaMalloc queries")||
     !ok(cudaMalloc(reinterpret_cast<void**>(&b.result),cap),message,"cudaMalloc result"))return false;
  b.capacity=cap;
 }
 // Большие пакеты разбиваются на части; один буфер повторно используется.
 for(std::size_t offset=0;offset<n;){
  const std::size_t count=std::min(n-offset,chunk);
  if(!ok(cudaMemcpy(b.queries,q+offset,count*sizeof(Query),cudaMemcpyHostToDevice),message,"H2D"))return false;
  checkKernel<<<unsigned((count+255)/256),256>>>(b.queries,b.result,count);
  if(!ok(cudaGetLastError(),message,"kernel launch"))return false;
  if(!ok(cudaMemcpy(out+offset,b.result,count,cudaMemcpyDeviceToHost),message,"D2H / kernel execution"))return false;
  offset+=count;
 }
 message.clear();return true;
}
}
