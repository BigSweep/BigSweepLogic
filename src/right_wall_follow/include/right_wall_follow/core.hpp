#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
namespace rw {
struct Point {double x,y;};
struct Wall {double distance=0, heading=0, confidence=0;};
inline double steering(double d,double h,double target) {
 return std::clamp(1.5*h-1.2*(d-target),-0.5,0.5);
}
// Orthogonal least-squares on one contiguous right-side segment.
inline Wall fit(const std::vector<Point>& a) {
 Wall w; if(a.size()<5) return w;
 double x=0,y=0,xx=0,yy=0,xy=0;
 for(auto p:a){x+=p.x;y+=p.y;} x/=a.size();y/=a.size();
 for(auto p:a){xx+=(p.x-x)*(p.x-x);yy+=(p.y-y)*(p.y-y);xy+=(p.x-x)*(p.y-y);}
 double h=0.5*std::atan2(2*xy,xx-yy);
 double c=std::cos(h),s=std::sin(h);
 double signed_d=c*y-s*x;
 double major=(xx+yy+std::hypot(xx-yy,2*xy))/2;
 double minor=std::max(0.0,xx+yy-major);
 if(signed_d>=0 || std::abs(h)>0.8 || major<0.02) return w;
 w.distance=-signed_d;w.heading=h;
 w.confidence=std::clamp(1.0-std::sqrt(minor/a.size())/0.04,0.0,1.0);return w;
}
inline bool fresh(double age,double limit){return age>=0 && age<limit;}
}
