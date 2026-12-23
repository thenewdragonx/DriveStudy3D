#include "collision_batch.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
using namespace drive::batch;
void check(bool v,const char* n){if(!v)throw std::runtime_error(n);std::cout<<"PASS "<<n<<'\n';}
int main(){
 const auto a=box(0,0,0,2,4);
 check(overlaps({a,box(0,0,1,2,4)}),"identical center");
 check(overlaps({a,box(2,0,0,2,4)}),"touching counts");
 check(!overlaps({a,box(2.01,0,0,2,4)}),"separated");
 check(overlaps({a,box(0,2.8,1.57079632679,2,4)}),"rotated overlap");
 check(!overlaps({a,box(0,3.01,1.57079632679,2,4)}),"rotated separation");
 std::mt19937 rng(42);std::uniform_real_distribution<double> xy(-7,7),angle(-3.14,3.14),size(.2,4);
 std::vector<Query> q{{a,a},{a,box(2,0,0,2,4)}};
 for(int i=0;i<8192;++i){auto b=box(xy(rng),xy(rng),angle(rng),size(rng),size(rng));q.push_back({a,b});}
 bool symmetry=true;for(auto& v:q)symmetry&=overlaps(v)==overlaps({v.b,v.a});
 check(symmetry,"SAT symmetry");
 Backend cpu(Mode::Cpu),automatic,forced(Mode::Cuda);std::vector<std::uint8_t> reference,out;
 cpu.evaluate(q,reference);check(cpu.lastUsed()==Used::Cpu,"CPU mode");
 automatic.evaluate(std::span(q).first(2),out);check(out==std::vector<std::uint8_t>({1,1})&&automatic.lastUsed()==Used::Cpu,"auto small batch");
 automatic.evaluate(q,out);check(out==reference,"auto large parity or fallback");
 forced.evaluate(q,out);check(out==reference,"forced CUDA parity or fallback");
 const auto used=forced.lastUsed();
 if(used==Used::Cuda){std::cout<<"GPU EXECUTED\n";check(forced.diagnostic().empty(),"CUDA no errors");}
 else {std::cout<<"GPU SKIPPED: "<<forced.diagnostic()<<'\n';check(!forced.diagnostic().empty(),"fallback diagnostic");}
 forced.evaluate(std::span(q).first(2),out);check(out.size()==2&&out[0]&&out[1],"reuse buffers or fallback");
 forced.evaluate({},out);check(out.empty(),"empty batch");

 check(parseThreshold(nullptr)==512&&parseThreshold("")==512&&parseThreshold("0")==512,"default/zero threshold");
 check(parseThreshold("1")==1&&parseThreshold("1048576")==1048576,"valid threshold bounds");
 check(parseThreshold("-1")==512&&parseThreshold("1048577")==512&&parseThreshold("12x")==512&&parseThreshold(" 12")==512,"invalid thresholds");
 Backend custom(Mode::Auto,10);
 custom.evaluate(std::span(q).first(9),out);
 check(custom.lastUsed()==Used::Cpu&&custom.stats().cpuQueries==9&&custom.stats().cudaBatches==0,"manual auto threshold");
 custom.evaluate(std::span(q).first(10),out);
 const auto cs=custom.stats();
 check(cs.cpuBatches+cs.cudaBatches==2&&cs.cpuQueries+cs.cudaQueries==19,"batch counters");
 check(cs.cudaBatches==1?cs.fallbacks==0:cs.fallbacks==1,"fallback accounting");
 custom.evaluate({},out);check(custom.stats().emptyBatches==1,"empty batch counter");
 custom.resetStats();check(custom.stats().cpuQueries==0&&custom.stats().cudaQueries==0&&custom.stats().fallbacks==0,"reset counters");
 // Проверка последней неполной части и повторного использования буфера.
 std::vector<Query> large(262145);
 for(std::size_t i=0;i<large.size();++i)large[i]=q[i%q.size()];
 cpu.evaluate(large,reference);forced.evaluate(large,out);
 check(out==reference&&out.size()==262145,"large multi-chunk parity or fallback");
 forced.evaluate(std::span(large).last(17),out);
 check(out==std::vector<std::uint8_t>(reference.end()-17,reference.end()),"small tail after large batch");
}
