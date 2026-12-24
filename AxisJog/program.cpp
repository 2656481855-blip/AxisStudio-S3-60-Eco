#include "program.hpp"
#include <algorithm>
#include <cmath>

namespace jog {
namespace {
struct Cubic {
    Q a,b,c,d;
    double h;
    Cubic(const ProgramNode& x,const ProgramNode& y):a(x.q),b((y.t-x.t)*1e-6*x.v),
        c(3.*(y.q-x.q)-(y.t-x.t)*1e-6*(2.*x.v+y.v)),
        d(2.*(x.q-y.q)+(y.t-x.t)*1e-6*(x.v+y.v)),h((y.t-x.t)*1e-6){}
    void at(double u,Q& q,Q& v) const{
        q=a+u*(b+u*(c+u*d));
        v=(b+u*(2.*c+3.*u*d))/h;
    }
};
}
void Program::interpolate(const ProgramNode& a,const ProgramNode& b,double u,Q& q,Q& v){
    Cubic(a,b).at(u,q,v);
}
bool Program::valid_interval(const ProgramNode& a,const ProgramNode& b){
    if(b.t<=a.t||b.t-a.t>maximum_interval||b.t>maximum_duration||
       !a.q.allFinite()||!a.v.allFinite()||!b.q.allFinite()||!b.v.allFinite())return false;
    const Cubic c(a,b);
    constexpr double maximum_rate=joint_rate*max_speed;
    for(int j=0;j<6;++j){
        if(std::max(std::abs(a.v(j)),std::abs(b.v(j)))>maximum_rate+1e-10||
           std::max(std::abs(2.*c.c(j)),std::abs(2.*c.c(j)+6.*c.d(j)))>
                    (accel+1e-10)*c.h*c.h)return false;
        if(std::abs(c.d(j))>1e-18){
            const double u=-c.c(j)/(3.*c.d(j));
            if(u>0.&&u<1.&&std::abs((c.b(j)+u*(2.*c.c(j)+3.*u*c.d(j)))/c.h)>maximum_rate+1e-10)
                return false;
        }
    }
    // The incoming program was already planned offline. Independently check
    // all 1 ms samples and interval boundaries against the controller model.
    const auto ticks=unsigned((b.t-a.t+999)/1000);
    for(unsigned i=0;i<=ticks;++i){
        Q q,v;c.at(double(i)/ticks,q,v);
        if(!q.allFinite()||!geometry_ok(q))return false;
    }
    return true;
}
bool Program::append(const ProgramNode& n){
    if(ready_||!id_||id_>=(Time(1)<<53)||count_<2||count_>maximum_nodes||
       filled_>=count_||!n.q.allFinite()||!n.v.allFinite()||!geometry_ok(n.q))return false;
    if(!filled_){if(n.t||!n.v.isZero(0.))return false;}
    else if(!valid_interval(nodes_[filled_-1],n))return false;
    nodes_[filled_++]=n;
    return true;
}
bool Program::finish(){
    if(ready_||filled_!=count_||filled_<2||!nodes_[filled_-1].v.isZero(0.))return false;
    ready_=true;return true;
}
bool Program::sample(double seconds,Q& q,Q& v) const{
    if(seconds>=duration()){q=goal();v.setZero();return true;}
    const double us=std::max(0.,seconds)*1e6;
    unsigned lo=0,hi=count_-1;
    while(hi-lo>1){const auto mid=(lo+hi)/2;if(nodes_[mid].t<=us)lo=mid;else hi=mid;}
    const auto& a=nodes_[lo];const auto& b=nodes_[hi];
    interpolate(a,b,(us-a.t)/(b.t-a.t),q,v);
    return false;
}
}
