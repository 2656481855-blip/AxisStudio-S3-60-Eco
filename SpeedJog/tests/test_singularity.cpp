// Offline only. The encoder follows the quantized previous target, with no
// physical drives, network or motion session involved.
#include "../../AxisJog/jog.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

namespace {
using namespace jog;

void rank_loss(){
    // The first and last Cartesian components are coupled. Neither dropping
    // the last request nor moving along its projection would be correct.
    J matrix=J::Identity();
    matrix.row(5)=matrix.row(0);
    Q request=Q::Zero(),solution;
    request(0)=request(5)=.02;
    assert(inverse_velocity(matrix,request,solution));
    assert((matrix*solution-request).norm()<1e-12);
    assert(std::abs(solution(5))<1e-12); // no spontaneous null-space motion
    request(5)=0;
    assert(!inverse_velocity(matrix,request,solution));
    assert(solution.isZero(0));
    matrix(0,0)=std::numeric_limits<double>::quiet_NaN();
    assert(!inverse_velocity(matrix,request,solution));

    // An elbow fold in this model (root of det(J) with respect to J3).
    // Keep the exact angles here: encoder rounding perturbs the rank.
    Q q;
    q<<2.0154784137177462,-.32839450036098872,-3.8207565715374025e-7,
       1.3590002471618545,1.1627862182230506,-1.4845838565344194;
    assert(geometry_ok(q));
    Controller controller;
    Input in;
    in.measured=in.previous_target=q;
    in.feedback_valid=in.target_valid=in.manual_permit=in.drive_ready=true;
    for(int i=0;i<25;++i){
        in.sampled=in.now+=1000;
        controller.tick(in);
    }
    assert(controller.settled());
    const Command z{Action::Start,Frame::Base,2,1,10,1,1,in.now+1000};
    for(int i=0;i<=20;++i){
        in.sampled=in.now+=1000;
        const auto& out=controller.tick(in,i?Command{}:z);
        assert(out.state==(i<20?State::Settling:State::Idle));
        assert(out.reason==Reason::Singular&&out.velocity.isZero(0));
        assert((out.target-q).isZero(0));
    }
}

struct Results {
    double first_speed=0, travel=0, transverse=0, tilt=0;
    int moving=0;
};

Results exercise(const Q& q,Frame frame,int axis,int sign){
    Controller controller;
    Input in;
    in.measured=in.previous_target=q;
    in.now=1000000;
    in.feedback_valid=in.target_valid=in.manual_permit=in.drive_ready=true;
    const auto tick=[&](Command cmd=Command{}){
        in.sampled=in.now+=1000;
        const Output before=controller.status();
        const Output out=controller.tick(in,cmd);
        assert(out.velocity.allFinite()&&out.target.allFinite());
        assert(out.velocity.cwiseAbs().maxCoeff()<=10*pi/180.+1e-12);
        assert((out.velocity-before.velocity).cwiseAbs().maxCoeff()<=(out.state==State::Braking||out.state==State::Settling?jog_decel:accel)*dt+1e-12);
        if(out.target_valid){
            std::int32_t counts[6];
            assert(as_counts(out.target,counts));
            in.measured=in.previous_target=measured_radians(counts);
        }
        return out;
    };
    for(int i=0;i<25;++i)tick();
    assert(controller.settled());
    const Pose a=tcp(q);
    const P d=frame==Frame::Tool?a.r.col(axis%3).eval():P::Unit(axis%3).eval();
    Results stats;
    double furthest=0;
    const auto record=[&](const Output& out){
        const Pose b=tcp(out.target);
        const P dp=b.p-a.p;
        const R dr=b.r*a.r.transpose();
        const Eigen::AngleAxisd aa(dr);
        const double transverse=axis<3?dp.cross(d).norm():dp.norm();
        const double tilt=axis<3?aa.angle():2*std::asin(.5*(dr*d-d).norm());
        stats.travel=sign*(axis<3?dp.dot(d):aa.angle()*aa.axis().dot(d));
        // Include the full braking tail: a fold can reverse progress even
        // when the net displacement of the braking segment is positive.
        assert(stats.travel>=furthest-1e-9);
        furthest=std::max(furthest,stats.travel);
        stats.transverse=std::max(stats.transverse,transverse);
        stats.tilt=std::max(stats.tilt,tilt);
    };
    Command held{Action::Start,frame,axis,sign,10,1,1,in.now+1000};
    Output out=tick(held);
    assert(out.state==State::Moving);
    const Q twist=jacobian(q)*out.velocity;
    const P chosen=axis<3?twist.head<3>().eval():twist.tail<3>().eval();
    const P other=axis<3?twist.tail<3>().eval():twist.head<3>().eval();
    stats.first_speed=sign*chosen.dot(d);
    assert(stats.first_speed>0&&chosen.cross(d).norm()<1e-11&&other.norm()<1e-11);
    held.action=Action::Continue;
    while(out.state==State::Moving&&stats.moving<3000){
        record(out);
        ++stats.moving;
        if(stats.moving==200)assert(stats.travel>0);
        if(in.now-held.issued>=40000){
            ++held.sequence;
            held.issued=in.now+1000;
            out=tick(held);
        }else out=tick();
    }
    assert(stats.moving>=200);
    const bool released=out.state==State::Moving;
    if(released){
        record(out);
        Command stop{};
        stop.action=Action::Stop;
        stop.token=held.token;
        out=tick(stop);
    }else assert(out.reason==Reason::Singular);
    for(int i=0;i<1000&&(out.state==State::Braking||out.state==State::Settling);++i){
        record(out);
        const Q prev=out.velocity;
        out=tick();
        for(int j=0;j<6;++j)assert(out.velocity(j)*prev(j)>=-1e-15);
    }
    assert(out.velocity.isZero(0));
    assert(released?(out.state==State::Idle&&out.reason==Reason::Released):
                     (out.state==State::Idle&&out.reason==Reason::Singular));
    if(stats.transverse>.000500001||stats.tilt>.25*pi/180.+1e-9)
        std::fprintf(stderr,"frame %d axis %d sign %d: %.6f mm / %.6f deg\n",
                     int(frame),axis,sign,1000*stats.transverse,stats.tilt*180/pi);
    assert(stats.transverse<=.000500001&&stats.tilt<=.25*pi/180.+1e-9);
    return stats;
}
}

int main(){
    using namespace jog;
    Q q;
    q<<.005366570500601053,-.94393509529450748,1.5359473263476888,
        -.29158833015921631,1.4812661534567113,-.945213115167717;
    std::int32_t counts[6];
    assert(as_counts(q,counts));
    q=measured_radians(counts);
    assert(geometry_ok(q));
    J j=jacobian(q);j.bottomRows<3>()*=.25;
    const double rcond=Eigen::FullPivLU<J>(j).rcond();
    assert(rcond>0&&rcond<.004); // the former policy stopped every direction

    Eigen::internal::set_is_malloc_allowed(false);
    rank_loss();
    Results x,y;
    double transverse=0,tilt=0;
    int released=0;
    for(auto frame:{Frame::Base,Frame::Tool})for(int axis=0;axis<6;++axis)for(int sign:{-1,1}){
        const auto result=exercise(q,frame,axis,sign);
        if(frame==Frame::Base&&sign==1&&axis==0)x=result;
        if(frame==Frame::Base&&sign==1&&axis==1)y=result;
        if(result.moving==3000)++released;
        transverse=std::max(transverse,result.transverse);
        tilt=std::max(tilt,result.tilt);
    }
    Eigen::internal::set_is_malloc_allowed(true);
    assert(x.moving==3000&&x.travel>.050); // well-supported direction at 20 mm/s
    assert(y.moving==3000&&y.travel>.010&&y.first_speed<.1*x.first_speed);
    std::printf("PASS singularity: rcond %.6g, 24 signed Base/Tool starts, %d held 3 s, "
                "X+ %.3f mm / Y+ %.3f mm after braking, max off-axis %.6f mm / %.6f deg, "
                "rank loss, smooth braking, no Eigen heap\n",
                rcond,released,x.travel*1000,y.travel*1000,transverse*1000,tilt*180/pi);
}
