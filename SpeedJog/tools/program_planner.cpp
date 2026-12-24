// Offline only: links the robot geometry, never EtherCAT or any device API.
#include "jog.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace jog;
namespace {
double peak(const Q& q){return q.cwiseAbs().maxCoeff();}
double angle(const R& a,const R& b){return Eigen::AngleAxisd(a*b.transpose()).angle();}
double smooth(double u){return u*u*u*(10.+u*(-15.+6.*u));}
struct Node {double t;Q q,v;int block;};
struct Curve {
    Pose a,b;P center=P::Zero(),x=P::Zero(),y=P::Zero();
    double radius=0.,begin=0.,sweep=0.;bool arc=false;
    Pose at(double u)const{
        P p=arc?P(center+radius*(std::cos(begin+u*sweep)*x+std::sin(begin+u*sweep)*y)):P(a.p+u*(b.p-a.p));
        return {p,Eigen::Quaterniond(a.r).slerp(u,Eigen::Quaterniond(b.r)).toRotationMatrix()};
    }
    double length()const{return arc?radius*sweep:(b.p-a.p).norm();}
};
Q error(const Pose& here,const Pose& goal){Q e;e.head<3>()=goal.p-here.p;Eigen::AngleAxisd aa(goal.r*here.r.transpose());e.tail<3>()=.25*aa.angle()*aa.axis();return e;}
Q inverse(const Pose& goal,Q q){
    for(int n=0;n<90;++n){
        const Pose here=tcp(q);const Q e=error(here,goal);
        if(e.head<3>().norm()<.000001&&e.tail<3>().norm()<.000004)return q;
        J j=jacobian(q);j.bottomRows<3>()*=.25;
        Eigen::JacobiSVD<J> svd(j,Eigen::ComputeFullU|Eigen::ComputeFullV);
        Q weights=svd.singularValues();
        const double lambda=std::max(1e-7,(.002-weights.minCoeff())*.01);
        for(int k=0;k<6;++k)weights(k)=weights(k)/(weights(k)*weights(k)+lambda*lambda);
        Q delta=svd.matrixV()*weights.asDiagonal()*svd.matrixU().transpose()*e;
        if(!delta.allFinite())break;
        if(peak(delta)>.03)delta*=.03/peak(delta);
        bool advanced=false;
        for(int ls=0;ls<10;++ls){Q next=q+delta;
            bool bounded=next.allFinite();for(int k=0;k<6;++k)bounded=bounded&&std::abs(next(k))<spec::limits[k]-.003;
            if(bounded&&error(tcp(next),goal).squaredNorm()<e.squaredNorm()){q=next;advanced=true;break;}
            delta*=.5;
        }
        if(!advanced)break;
    }
    throw std::runtime_error("Cartesian IK failed or discontinuous; adjust path");
}
Q hermite(const Node&a,const Node&b,double u){double h=b.t-a.t;return (2*u*u*u-3*u*u+1)*a.q+(u*u*u-2*u*u+u)*h*a.v+(-2*u*u*u+3*u*u)*b.q+(u*u*u-u*u)*h*b.v;}
std::vector<Node> all;
void append(const Q& start,const Q& goal,const Curve* curve,double speed,int block){
    const double span=peak(goal-start);
    const double dist=curve?curve->length():0.,rotation=curve?angle(curve->a.r,curve->b.r):0.;
    if(span<1e-8&&dist<1e-8&&rotation<1e-8)return;
    const int n=std::max({32,int(std::ceil(span/.002)),int(std::ceil(dist/.00025)),int(std::ceil(rotation/.001))});
    if(all.size()+n>4097)throw std::runtime_error("Too many path nodes; split program");
    const double rate=curve?joint_rate*max_speed:speed*pi/180.;
    double duration=std::max({.2,1.9*span/rate,std::sqrt(6.*span/.18),curve?1.9*dist/(speed*.001):0.,1.9*rotation/(joint_rate*max_speed)});
    std::vector<Node> leg;leg.reserve(n+1);Q previous=start;
    for(int i=0;i<=n;++i){double z=double(i)/n,u=smooth(z);Q q=i==0?start:curve?inverse(curve->at(u),previous):Q(start+u*(goal-start));
        if(!geometry_ok(q))throw std::runtime_error("Path violates robot geometry or limits");
        if(curve&&peak(q-previous)>.03)throw std::runtime_error("IK branch jump");
        leg.push_back({duration*z,q,Q::Zero(),block});previous=q;
    }
    for(int i=1;i<n;++i)leg[i].v=(leg[i+1].q-leg[i-1].q)/(leg[i+1].t-leg[i-1].t);
    double ratio=1.;
    for(int i=1;i<=n;++i){const auto&a=leg[i-1];const auto&b=leg[i];double h=b.t-a.t;
        Q c=3.*(b.q-a.q)/(h*h)-(2.*a.v+b.v)/h;
        Q d=-2.*(b.q-a.q)/(h*h*h)+(a.v+b.v)/(h*h);
        ratio=std::max({ratio,peak(a.v)/rate,peak(b.v)/rate,std::sqrt(std::max(peak(2.*c),peak(2.*c+6.*h*d))/.18)});
        for(int k=0;k<6;++k)if(std::abs(d(k))>1e-14){double at=-c(k)/(3.*d(k));if(at>0&&at<h)ratio=std::max(ratio,std::abs(a.v(k)+2.*c(k)*at+3.*d(k)*at*at)/rate);}
        for(int s=0;s<=8;++s){double u=s/8.,z=(i-1+u)/n;Q q=hermite(a,b,u);
            if(!geometry_ok(q))throw std::runtime_error("Interpolated path violates geometry");
            if(curve){const Pose p=tcp(q),aim=curve->at(smooth(z));
                if((p.p-aim.p).norm()>.0001||angle(p.r,aim.r)>.000872665)throw std::runtime_error("Cartesian spline tolerance exceeded");
                const Q v=a.v+2.*c*(u*h)+3.*d*(u*h)*(u*h);const Q twist=jacobian(q)*v;
                ratio=std::max({ratio,twist.head<3>().norm()/(speed*.001),twist.tail<3>().norm()/(joint_rate*max_speed)});
            }
        }
    }
    ratio*=1.015;
    const double offset=all.back().t;
    if(offset+duration*ratio>85.)throw std::runtime_error("Program exceeds 85 seconds; split program");
    for(int i=1;i<=n;++i){leg[i].t=offset+leg[i].t*ratio;leg[i].v/=ratio;all.push_back(leg[i]);}
}
std::pair<Curve,Curve> circle(const Pose&a,const Pose&b,const Pose&c){
    const P u=b.p-a.p,v=c.p-a.p,w=u.cross(v);
    if(std::min({u.norm(),v.norm(),(b.p-c.p).norm()})<.00002||w.norm()/v.norm()<.00002)throw std::runtime_error("Circle points overlap or are collinear");
    const P offset=(v.cross(w)*u.squaredNorm()+w.cross(u)*v.squaredNorm())/(2*w.squaredNorm());
    const P center=a.p+offset,x=-offset.normalized(),y=w.normalized().cross(x);
    auto az=[&](const P&p){const P d=p-center;double z=std::atan2(d.dot(y),d.dot(x));return z>0?z:z+2*pi;};
    double via=az(b.p),end=az(c.p);if(!(0<via&&via<end&&end<2*pi))throw std::runtime_error("Invalid circle sweep");
    Curve first{a,b},second{b,c};for(Curve*p:{&first,&second}){p->center=center;p->x=x;p->y=y;p->radius=offset.norm();p->arc=true;}
    first.sweep=via;second.begin=via;second.sweep=end-via;return {first,second};
}
Q read_q(){Q q;for(int i=0;i<6;++i)if(!(std::cin>>q(i))||!std::isfinite(q(i)))throw std::runtime_error("Invalid joint vector");if(!geometry_ok(q))throw std::runtime_error("Point violates geometry or joint limits");return q;}
}
int main(){try{
    std::ios::sync_with_stdio(false);int count=0;
    P tool;
    const bool custom=std::cin.peek()=='T';
    if(custom){
        std::string prefix;
        if(!(std::cin>>prefix>>tool[0]>>tool[1]>>tool[2])||prefix!="TCP"||!tool.allFinite())throw std::runtime_error("Invalid TCP");
    }
    ToolScope scope(custom?tool.data():nullptr);
    if(!(std::cin>>count)||count<1||count>100)throw std::runtime_error("Invalid block count");
    Q start=read_q();all.push_back({0.,start,Q::Zero(),0});
    for(int block=0;block<count;++block){int type;double speed;if(!(std::cin>>type>>speed)||type<0||type>2||!std::isfinite(speed)||speed<1||speed>(type?40:20))throw std::runtime_error("Invalid motion block");
        Q goal=read_q();start=all.back().q;
        if(type==0)append(start,goal,nullptr,speed,block);
        else if(type==1){Curve line{tcp(start),tcp(goal)};append(start,goal,&line,speed,block);}
        else {Q via=read_q();auto arcs=circle(tcp(start),tcp(via),tcp(goal));append(start,via,&arcs.first,speed,block);append(all.back().q,goal,&arcs.second,speed,block);}
    }
    std::string extra;if(std::cin>>extra)throw std::runtime_error("Unexpected trailing input");
    if(all.size()<2)throw std::runtime_error("Program has no motion");
    std::vector<Node> dense;dense.push_back(all.front());
    for(std::size_t i=1;i<all.size();++i){const auto&a=all[i-1];const auto&b=all[i];double h=b.t-a.t;
        const int count=std::max(1,int(std::ceil(h/.04)));
        const Q c=3.*(b.q-a.q)/(h*h)-(2.*a.v+b.v)/h,d=-2.*(b.q-a.q)/(h*h*h)+(a.v+b.v)/(h*h);
        for(int j=1;j<=count;++j){double u=double(j)/count,t=u*h;
            dense.push_back(j==count?b:Node{a.t+t,hermite(a,b,u),a.v+2.*c*t+3.*d*t*t,b.block});}
    }
    if(dense.size()>4097)throw std::runtime_error("Too many timed nodes; split program");
    std::cout<<dense.size()<<'\n'<<std::setprecision(17);
    for(const auto& n:dense){std::cout<<std::llround(n.t*1e6);for(int k=0;k<6;++k)std::cout<<' '<<n.q(k);for(int k=0;k<6;++k)std::cout<<' '<<n.v(k);const P position=tcp(n.q).p;for(int k=0;k<3;++k)std::cout<<' '<<position(k);std::cout<<' '<<n.block<<'\n';}
    return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
