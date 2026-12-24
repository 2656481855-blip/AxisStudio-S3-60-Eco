#include "jog.hpp"
#include <cmath>
#include <algorithm>
#ifdef AXIS_VENDOR_MESH
#include "vendor_mesh.hpp"
#endif

namespace jog {
namespace {
using RowR=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
struct Chain {
    Pose links[spec::nlinks];
    P physical_tip;
    explicit Chain(const Q& q){
        links[0]={P::Zero(),R::Identity()};
        int i=1;
        for(auto& j:spec::joints){
            const auto& a=links[j.parent];
            auto& b=links[i++];
            b.p=a.p+a.r*Eigen::Map<const P>(j.t);
            b.r.noalias()=a.r*Eigen::Map<const RowR>(j.r);
            if(j.axis>=0)b.r*=Eigen::AngleAxisd(q(j.axis),P::UnitZ()).toRotationMatrix();
        }
        physical_tip=links[spec::end].p;
        if(ToolScope::current)
            links[spec::end].p=links[6].p+links[6].r*Eigen::Map<const P>(ToolScope::current);
    }
    J differential()const{
        J j;
        for(int i=0;i<6;++i){
            const auto& a=links[i+1];
            j.block<3,1>(0,i)=a.r.col(2).cross(links[spec::end].p-a.p);
            j.block<3,1>(3,i)=a.r.col(2);
        }
        return j;
    }
};
}
Pose tcp(const Q& q){return Chain(q).links[spec::end];}
J jacobian(const Q& q){return Chain(q).differential();}

namespace {
// A custom TCP need not coincide with the finger mesh. Check both references
// against the same finite solids used by collision detection.
bool tip_clear(const P& tip,double margin){
    if(!tip.allFinite())return false;
    for(const auto& box:spec::boxes){
        const P delta=(tip-Eigen::Map<const P>(box.p)).cwiseAbs()-Eigen::Map<const P>(box.half);
        if(delta.cwiseMax(0.).squaredNorm()<=margin*margin)return false;
    }
    return true;
}
bool geometry_check(const Q& q,double margin,const Q* from=nullptr){
    if(!q.allFinite())return false;
    for(int i=0;i<6;++i)if(std::abs(q(i))>=spec::limits[i]-.003)return false;
    Chain c(q);
    if(!tip_clear(c.physical_tip,margin)||
       (ToolScope::current&&!tip_clear(c.links[spec::end].p,margin)))return false;
#ifdef AXIS_VENDOR_MESH
    (void)from;
    return vendor_mesh_clear(c.links);
#else
    // Recovery compares individual constraints, not only the minimum distance:
    // increasing one gap must never conceal a different, decreasing gap.
    const Chain prior=from?Chain(*from):c;
    P world[spec::balls];
    P lo[spec::nlinks],hi[spec::nlinks];
    for(int i=0;i<spec::nlinks;++i){lo[i].setConstant(1e9);hi[i].setConstant(-1e9);}
    int i=0;
    for(const auto& b:spec::spheres){
        const auto& f=c.links[b.link];
        const P p=f.p+f.r*Eigen::Map<const P>(b.p);
        world[i++]=p;
        const double r=b.r+margin;
        hi[b.link]=hi[b.link].cwiseMax(p+P::Constant(r));
        lo[b.link]=lo[b.link].cwiseMin(p-P::Constant(r));
        for(const auto& box:spec::boxes){
            const P delta=(p-Eigen::Map<const P>(box.p)).cwiseAbs()-Eigen::Map<const P>(box.half);
            const double distance=delta.cwiseMax(0.).squaredNorm();
            if(distance<=r*r){
                if(!from||distance<=b.r*b.r)return false;
                const auto& f0=prior.links[b.link];
                const P p0=f0.p+f0.r*Eigen::Map<const P>(b.p);
                const P d0=(p0-Eigen::Map<const P>(box.p)).cwiseAbs()-Eigen::Map<const P>(box.half);
                const double before=d0.cwiseMax(0.).squaredNorm();
                if(before>r*r||distance+1e-16<before)return false;
            }
        }
    }
    for(const auto& group:spec::pairs){
        int a=spec::spheres[group.a].link,b=spec::spheres[group.c].link;
        if((hi[a].array()<lo[b].array()).any()||(hi[b].array()<lo[a].array()).any())continue;
        for(int u=group.a;u<group.b;++u)for(int v=group.c;v<group.d;++v){
            const double d=spec::spheres[u].r+spec::spheres[v].r+margin;
            const double distance=(world[u]-world[v]).squaredNorm();
            if(distance<=d*d){
                const auto& su=spec::spheres[u];const auto& sv=spec::spheres[v];
                const double hard=su.r+sv.r;
                if(!from||distance<=hard*hard)return false;
                const P pu=prior.links[a].p+prior.links[a].r*Eigen::Map<const P>(su.p);
                const P pv=prior.links[b].p+prior.links[b].r*Eigen::Map<const P>(sv.p);
                const double before=(pu-pv).squaredNorm();
                if(before>d*d||distance+1e-16<before)return false;
            }
        }
    }
    return true;
#endif
}
}
bool geometry_ok(const Q& q){return geometry_check(q,.001);}
bool geometry_feedback_ok(const Q& q){return geometry_check(q,0.);}
bool geometry_transition_ok(const Q& from,const Q& to){
    return from.allFinite()&&geometry_check(to,.001,&from);
}
Q measured_radians(const std::int32_t* inc){
    Q q;
    for(int i=0;i<6;++i)q(i)=(inc[i]*360./counts_per_turn-spec::zero_deg[i])*spec::signs[i]*pi/180.;
    return q;
}
bool as_counts(const Q& q,std::int32_t* inc){
    if(!q.allFinite())return false;
    for(int i=0;i<6;++i)if(std::abs(q(i))>=spec::limits[i])return false;
    for(int i=0;i<6;++i)
        inc[i]=std::lround((q(i)*180./pi*spec::signs[i]+spec::zero_deg[i])*counts_per_turn/360.);
    return true;
}
}
