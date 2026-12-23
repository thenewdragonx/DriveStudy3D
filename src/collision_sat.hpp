#pragma once
#include "collision_batch.hpp"
#if defined(__CUDACC__)
#define DRIVE_HD __host__ __device__
#else
#define DRIVE_HD
#endif
namespace drive::batch::detail {
DRIVE_HD inline double absd(double a){return a<0?-a:a;}
DRIVE_HD inline double radius(const Box& b,double x,double z){
 return b.halfLength*absd(b.fx*x+b.fz*z)+b.halfWidth*absd(b.fz*x-b.fx*z);
}
DRIVE_HD inline bool separated(const Query& q,double x,double z){
 return absd((q.b.x-q.a.x)*x+(q.b.z-q.a.z)*z)>radius(q.a,x,z)+radius(q.b,x,z);
}
DRIVE_HD inline bool sat(const Query& q){
 return !separated(q,q.a.fx,q.a.fz)&&!separated(q,q.a.fz,-q.a.fx)&&
        !separated(q,q.b.fx,q.b.fz)&&!separated(q,q.b.fz,-q.b.fx);
}
}
#undef DRIVE_HD
