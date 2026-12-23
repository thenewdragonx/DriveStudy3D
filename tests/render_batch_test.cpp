#include "render_batch.hpp"
#include <iostream>
#include <cstdlib>
#include <cstring>
int main(int argc,char** argv){
 using namespace drive::render;
 if(argc==2&&std::strcmp(argv[1],"--vertex")==0){std::cout<<vertexShader;return 0;}
 if(argc==2&&std::strcmp(argv[1],"--fragment")==0){std::cout<<fragmentShader;return 0;}
 auto check=[](bool b,const char* label){if(!b){std::cerr<<"FAIL "<<label<<'\n';std::exit(1);}std::cout<<"PASS "<<label<<'\n';};
 const float m[]{1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
 auto i=instance(m,.2f,.3f,.4f);
 check(i.model[0]==1&&i.model[12]==13&&i.model[15]==16,"column-major matrix intact");
 check(i.color==std::array<float,3>{.2f,.3f,.4f},"RGB intact");
 check(sizeof(Instance)==76&&offsetof(Instance,color)==64,"GPU attribute layout");
 Frame frame;frame.get(Group::WorldBoxes).push_back(i);frame.get(Group::Cabin).push_back(i);
 frame.get(Group::Exterior).push_back(i);frame.get(Group::Lenses).push_back(i);
 check(visibleGroups(true,false)==std::array{Group::WorldBoxes,Group::Lenses,Group::Cabin},"driver pass");
 check(visibleGroups(false,true)==std::array{Group::WorldBoxes,Group::Lenses,Group::Exterior},"side mirror / chase");
 check(visibleGroups(false,false)==std::array{Group::WorldBoxes,Group::Lenses,Group::Count},"center mirror");
 const auto capacity=frame.get(Group::WorldBoxes).capacity();frame.clear();
 check(std::all_of(frame.groups.begin(),frame.groups.end(),[](auto& p){return p.empty();}),"clear all groups");
 check(frame.get(Group::WorldBoxes).capacity()==capacity,"reuse instance storage");
 for(int n=0;n<64;++n)frame.get(Group::WorldBoxes).push_back(i);
 check(frame.get(Group::WorldBoxes).size()==64&&frame.get(Group::Cabin).empty(),"group isolation");
}
