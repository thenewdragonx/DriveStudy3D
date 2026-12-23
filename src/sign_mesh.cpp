#include "sign_mesh.hpp"
#include <array>
#include <cmath>
#include <numbers>
#include <string>
#include <initializer_list>
namespace drive::traffic {
namespace {
using P=std::array<float,2>;using C=std::array<float,3>;
constexpr C white{.98f,.98f,.95f},red{.85f,.035f,.035f},black{.025f,.025f,.025f},blue{.035f,.26f,.78f},yellow{1,.83f,.05f},grey{.48f,.48f,.48f};
struct Builder {
 std::vector<Vertex2> v;
 void tri(P a,P b,P c,C color){for(auto p:{a,b,c})v.push_back({p[0],p[1],color[0],color[1],color[2]});}
 void poly(std::initializer_list<P> p,C c){if(p.size()<3)return;auto a=p.begin();for(auto i=a+1;i+1!=p.end();++i)tri(*a,*i,*(i+1),c);}
 void rect(float x,float y,float w,float h,C c){poly({{x-w/2,y-h/2},{x+w/2,y-h/2},{x+w/2,y+h/2},{x-w/2,y+h/2}},c);}
 void line(P a,P b,float w,C c){
  float dx=b[0]-a[0],dy=b[1]-a[1],l=std::hypot(dx,dy);if(l==0)return;
  P n{-dy/l*w/2,dx/l*w/2};
  poly({{a[0]+n[0],a[1]+n[1]},{a[0]-n[0],a[1]-n[1]},{b[0]-n[0],b[1]-n[1]},{b[0]+n[0],b[1]+n[1]}},c);
 }
 void circle(float x,float y,float r,C c,int n=48,float rotate=0){
  for(int i=0;i<n;++i){float a=rotate+float(2*std::numbers::pi*i/n),b=rotate+float(2*std::numbers::pi*(i+1)/n);
   tri({x,y},{x+r*std::cos(a),y+r*std::sin(a)},{x+r*std::cos(b),y+r*std::sin(b)},c);}
 }
 void triangle(float s,bool down,C c){
  const float k=down?-1.f:1.f;poly({{0,.53f*s*k},{-.50f*s,-.34f*s*k},{.50f*s,-.34f*s*k}},c);
 }
 // compact geometric glyphs, clear at driving distances; not a GOST font.
 void text(const std::string& str,float h,float y,C c){
  const float w=h*.53f, gap=w*.23f, advance=w+gap;
  float cx=-(float(str.size())-1)*advance/2;
  for(char ch:str){
   auto stroke=[&](float ax,float ay,float bx,float by){line({cx+ax*w,y+ay*h},{cx+bx*w,y+by*h},h*.105f,c);};
   constexpr std::array<unsigned,10> masks{0x3f,0x06,0x5b,0x4f,0x66,0x6d,0x7d,0x07,0x7f,0x6f};
   if(ch>='0'&&ch<='9'){
    const auto mask=masks[ch-'0'];
    const float a[7][4]={{-.5f,.5f,.5f,.5f},{.5f,.5f,.5f,0},{.5f,0,.5f,-.5f},{-.5f,-.5f,.5f,-.5f},{-.5f,0,-.5f,-.5f},{-.5f,.5f,-.5f,0},{-.5f,0,.5f,0}};
    for(int i=0;i<7;++i)if(mask&(1u<<i))stroke(a[i][0],a[i][1],a[i][2],a[i][3]);
   }else if(ch=='S'){stroke(.5,.5,-.5,.5);stroke(-.5,.5,-.5,0);stroke(-.5,0,.5,0);stroke(.5,0,.5,-.5);stroke(.5,-.5,-.5,-.5);}
   else if(ch=='C'){stroke(.5,.5,-.5,.5);stroke(-.5,.5,-.5,-.5);stroke(-.5,-.5,.5,-.5);}
   else if(ch=='T'){stroke(-.5,.5,.5,.5);stroke(0,.5,0,-.5);}
   else if(ch=='O'){stroke(-.5,.5,.5,.5);stroke(.5,.5,.5,-.5);stroke(.5,-.5,-.5,-.5);stroke(-.5,-.5,-.5,.5);}
   else if(ch=='P'){stroke(-.5,-.5,-.5,.5);stroke(-.5,.5,.5,.5);stroke(.5,.5,.5,0);stroke(.5,0,-.5,0);}
   else if(ch=='N'){stroke(-.5,-.5,-.5,.5);stroke(-.5,.5,.5,.5);stroke(.5,.5,.5,-.5);}
   cx+=advance;
  }
 }
 void pedestrian(bool left){
  const float s=left?-1.f:1.f;
  auto p=[&](float x,float y){return P{s*x,y};};
  circle(0,.17,.047,black,20);
  line(p(0,.12),p(-.025,-.08),.068,black);
  line(p(0,.10),p(.13,.025),.037,black);line(p(-.005,.09),p(-.14,.005),.037,black);
  line(p(-.025,-.07),p(.10,-.25),.052,black);line(p(-.025,-.07),p(-.16,-.25),.052,black);
  for(int i=-2;i<=2;++i)rect(i*.12f,-.29f,.065f,.024f,black);
 }
};
}
std::vector<Vertex2> signMesh(Glyph glyph,int speed){
 Builder b;
 switch(glyph){
 case Glyph::Speed:
 case Glyph::EndSpeed:
  b.circle(0,0,.50f,glyph==Glyph::Speed?red:grey);
  b.circle(0,0,.425f,white);
  b.text(std::to_string(speed),speed>=100?.33f:.40f,0,black);
  if(glyph==Glyph::EndSpeed)for(int i=-2;i<=2;++i){
   const float off=i*.035f;
   b.line({-.33f+off,-.33f-off},{.33f+off,.33f-off},.018f,grey);
  }
  break;
 case Glyph::Stop:
  b.circle(0,0,.54f,white,8,float(std::numbers::pi/8));
  b.circle(0,0,.51f,red,8,float(std::numbers::pi/8));
  b.text("STOP",.29f,0,white);break;
 case Glyph::Yield:
  b.triangle(1,true,red);b.triangle(.73f,true,white);break;
 case Glyph::Priority:
  b.poly({{0,.54f},{.54f,0},{0,-.54f},{-.54f,0}},black);
  b.poly({{0,.51f},{.51f,0},{0,-.51f},{-.51f,0}},white);
  b.poly({{0,.39f},{.39f,0},{0,-.39f},{-.39f,0}},yellow);break;
 case Glyph::CrossRight: case Glyph::CrossLeft:
  b.rect(0,0,1,1,white);b.rect(0,0,.95f,.95f,blue);
  b.poly({{0,.43f},{-.43f,-.34f},{.43f,-.34f}},white);
  b.pedestrian(glyph==Glyph::CrossLeft);break;
 case Glyph::StopLine:
  b.rect(0,0,1,.47f,black);b.rect(0,0,.96f,.43f,white);b.text("CTON",.28f,0,black);break;
 }
 return b.v;
}
}
