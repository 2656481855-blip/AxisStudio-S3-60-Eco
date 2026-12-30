#include "jog.hpp"
#include "program.hpp"
#include <algorithm>
#include <cmath>
namespace jog {
namespace {
double peak(const Q& v){return v.cwiseAbs().maxCoeff();}
// Following bound sized for the 40 deg/s ceiling with margin (45 deg/s x
// 100 ms + 2 mrad).  It was originally sized for only 10 deg/s.
constexpr double absolute_error=joint_rate*45*tracking_window*1e-6+.002;
bool valid(const Command& c){
    if(c.frame==Frame::Program)return !c.preset&&c.token&&c.program&&c.program->ready()&&
        c.program_id==c.program->id()&&c.axis==0&&c.sign==0&&c.speed==max_speed;
    if(c.frame==Frame::Point)return c.preset==0&&c.token&&c.speed>=1&&c.speed<=max_speed&&
        c.axis==0&&c.sign==0&&c.goal.allFinite();
    return c.preset>=0&&c.preset<=3&&c.token>0&&c.axis>=0&&c.axis<6&&(c.sign==1||c.sign==-1)&&c.speed>=1&&c.speed<=max_speed&&
        (c.frame==Frame::Joint||c.frame==Frame::Base||c.frame==Frame::Tool);
}
// Use one trapezoidal (or triangular) profile for every axis. Velocity and
// acceleration caps refer to the largest joint displacement in radians.
struct PointProfile {
    Q delta;
    double length,rate,ramp,duration;
    PointProfile(const Q& origin,const Command& c):
        delta(c.goal-origin),length(peak(delta)),
        rate(std::min(c.speed*joint_rate,std::sqrt(length*accel))),
        ramp(rate/accel),duration(rate>0?length/rate+ramp:0.){}
    bool sample(const Q& origin,const Command& c,double t,Q& next,Q& v)const{
        if(t>=duration){next=c.goal;v.setZero();return true;}
        const double remaining=duration-t;
        double distance=rate*(t-.5*ramp),speed=rate;
        if(t<ramp){speed=accel*t;distance=.5*speed*t;}
        else if(remaining<ramp){speed=accel*remaining;distance=length-.5*speed*remaining;}
        next=origin+delta*(distance/length);
        v=delta*(speed/length);
        return false;
    }
};
bool stroke_end(const Command& c,const Q& from,const Q& end){
    const double mm[]={0.,.5,1.,2.}, degrees[]={0.,.1,.5,1.};
    const double angular=degrees[c.preset]*pi/180.;
    if(c.frame==Frame::Joint)return std::abs(end(c.axis)-from(c.axis))>=angular;
    const Pose a=tcp(from),b=tcp(end);
    if(c.axis<3)return (b.p-a.p).norm()*1000.>=mm[c.preset];
    return Eigen::AngleAxisd(b.r*a.r.transpose()).angle()>=angular;
}
P direction(const Pose& start,const Command& c){
    const int i=c.axis%3;
    if(c.frame==Frame::Tool)return c.sign*start.r.col(i);
    return c.sign*P::Unit(i);
}
bool velocity(const Q& q,const Command& c,const Pose& start,Q& v){
    v.setZero();
    if(c.frame==Frame::Joint){
        // Joint jog specifies angular speed. Its TCP linear speed is not a
        // Cartesian jog request and must not impose the Cartesian speed cap.
        v(c.axis)=c.sign*joint_rate*c.speed;
        return v.allFinite();
    }
    const J j=jacobian(q);
    {
        Q twist=Q::Zero();
        const P d=direction(start,c);
        if(c.axis<3)twist.head<3>()=.002*c.speed*d;
        else twist.tail<3>()=joint_rate*c.speed*d;
        J scaled=j;
        scaled.bottomRows<3>()*=.25;
        twist.tail<3>()*=.25;
        if(!inverse_velocity(scaled,twist,v))return false;
    }
    const double ratio=std::max({1.,peak(v)/(joint_rate*c.speed),
                       (j.topRows<3>()*v).norm()/(.002*c.speed)});
    v/=ratio;
    return v.allFinite();
}
// Scale all axes together. A release cannot reverse an axis or change the
// selected direction, and the last velocity increment ends at exact zero.
Q approach(const Q& v,const Q& goal,double step,double slope=accel){
    const Q delta=goal-v;
    const double amp=peak(delta);
    if(amp<=slope*step)return goal;
    return v+delta*(slope*step/amp);
}
Q braking_travel(const Q& v){
    // Keep reserving the full original stopping corridor. Manual braking
    // follows a shorter prefix of the same straight joint-space segment.
    return v*(.5*(peak(v)/accel+2.*dt));
}
bool quantized_geometry_ok(const Q& q){
    std::int32_t counts[6];
    return as_counts(q,counts)&&geometry_feedback_ok(measured_radians(counts));
}
// A single-axis Tool command also has a fixed world axis for the entire
// gesture. Re-anchoring it every tick would conceal cumulative path drift.
bool on_path(const Pose& start,const P& axis,bool linear,const Pose& pose){
    constexpr double position=.0005,angle=.25*pi/180.;
    const P delta=pose.p-start.p;
    if(linear){
        return delta.cross(axis).squaredNorm()<=position*position&&
            (pose.r-start.r).squaredNorm()<=4.*(1.-std::cos(angle));
    }
    // For a rotation about axis, the relative rotation leaves axis fixed.
    return delta.squaredNorm()<=position*position&&
        (pose.r*(start.r.transpose()*axis)-axis).squaredNorm()<=2.*(1.-std::cos(angle));
}
bool forward(const Pose& a,const Pose& b,const P& axis,bool linear){
    if(linear)return (b.p-a.p).dot(axis)>=-1e-12;
    const R r=b.r*a.r.transpose();
    return P(r(2,1)-r(1,2),r(0,2)-r(2,0),r(1,0)-r(0,1)).dot(axis)>=-2e-12;
}
// Near a fold, a velocity that is feasible now may reverse TCP progress
// during a subsequent stop. Check both position and orientation through
// the same proportional braking segment used for geometry checks.
bool tcp_step(const Pose& start,const Command& c,const Q& current,const Q& before,
              const Q& desired,double step,Q& v){
    const bool linear=c.axis<3;
    const P axis=direction(start,c);
    const Pose here=tcp(current);
    const auto viable=[&](const Q& rate){
        const Q next=current+(before+rate)*(.5*step);
        const Q finish=braking_travel(rate);
        const Pose end=tcp(next+finish);
        if(!on_path(start,axis,linear,end))return false;
        // The net displacement of the last half can still be positive
        // when the tangent has already turned back just before the end.
        const Q tangent=jacobian(next+finish)*rate;
        if(axis.dot(linear?tangent.head<3>():tangent.tail<3>()) < -1e-12)return false;
        const Pose middle=tcp(next+.5*finish);
        if(!on_path(start,axis,linear,middle)||!forward(middle,end,axis,linear))return false;
        const Pose first=tcp(next);
        return on_path(start,axis,linear,first)&&forward(here,first,axis,linear)&&
               forward(first,middle,axis,linear);
    };
    // Intersect the requested velocity ray with the per-axis acceleration
    // limits. Blending the previous tangent with the current one at every step
    // can otherwise spend the entire path tolerance while leaving a fold.
    const double increment=accel*step;
    double lower=0.,upper=1.;
    for(int i=0;i<6;++i){
        if(std::abs(desired(i))<1e-15){
            if(std::abs(before(i))>increment)lower=2.;
            continue;
        }
        const double a=(before(i)-increment)/desired(i),b=(before(i)+increment)/desired(i);
        lower=std::max(lower,std::min(a,b));
        upper=std::min(upper,std::max(a,b));
    }
    if(lower<=upper)v=upper*desired;
    if(viable(v))return true;
    // Limit the requested speed *before* acceleration limiting to preserve
    // steering authority at low speeds. Never accept an untested trial.
    v=approach(before,Q::Zero(),step);
    if(!viable(v))return false;
    double low=0.,high=lower<=upper?upper:1.;
    for(int i=0;i<9;++i){
        const double mid=(low+high)*.5;
        const Q trial=approach(before,mid*desired,step);
        if(viable(trial)){low=mid;v=trial;}
        else high=mid;
    }
    return !v.isZero(0.);
}
}
bool inverse_velocity(const J& matrix,const Q& request,Q& solution){
    solution.setZero();
    if(!matrix.allFinite()||!request.allFinite())return false;
    // A small singular value does not forbid every Cartesian direction.
    // Solve only supported components, and verify the requested direction
    // rather than rejecting the whole pose by its condition number.
    const Eigen::JacobiSVD<J> svd(matrix,Eigen::ComputeFullU|Eigen::ComputeFullV);
    const Q sigma=svd.singularValues();
    if(!sigma.allFinite())return false;
    const Q components=svd.matrixU().transpose()*request;
    Q rates=Q::Zero();
    const double cutoff=sigma(0)*1e-10;
    for(int i=0;i<6;++i)if(sigma(i)>cutoff)rates(i)=components(i)/sigma(i);
    solution.noalias()=svd.matrixV()*rates;
    // No damping-induced drift or null-space motion is substituted for an
    // unavailable commanded direction. Rate limiting is uniform afterwards.
    if(solution.allFinite()&&
       (matrix*solution-request).norm()<=request.norm()*1e-8+1e-12)return true;
    solution.setZero();
    return false;
}
void Controller::fault(Reason why){
    o.state=State::Fault;o.reason=why;o.target_valid=false;o.velocity.setZero();
    latch=true;
}
void Controller::stop(Reason why,bool trip){
    if(o.state==State::Moving){
        o.state=State::Braking;o.reason=why;
    }
    if(trip&&o.state!=State::Idle){
        if(!latch)o.reason=why;
        latch=true;
    }
}
void Controller::remember(const Q& target,Time at){
    if(history_size){
        auto& newest=history[(history_first+history_size-1)%history.size()];
        if(newest.at==at){newest.q=target;return;}
    }
    if(history_size==history.size()){
        history_first=(history_first+1)%history.size();--history_size;
    }
    history[(history_first+history_size)%history.size()]={target,at};
    ++history_size;
}
bool Controller::follows(const Input& in){
    if(o.state==State::Idle){
        // A new gesture cannot borrow targets from an earlier movement.
        history_first=history_size=0;remember(in.previous_target,in.now);
    }else{
        while(history_size&&in.now-history[history_first].at>tracking_window){
            history_first=(history_first+1)%history.size();--history_size;
        }
        // This PDO target was submitted after the preceding tick. Giving it
        // that tick's timestamp avoids extending its age by another cycle.
        // Never put this cycle's not-yet-submitted proposal into the history.
        remember(in.previous_target,last);
    }
    if(peak(in.measured-o.target)>absolute_error)return false;
    for(std::size_t i=0;i<history_size;++i){
        const auto& sample=history[(history_first+i)%history.size()];
        if(sample.at<=in.now&&in.now-sample.at<=tracking_window&&peak(in.measured-sample.q)<=.002)
            return true;
    }
    return false;
}
bool Controller::accept(const Command& c,Time now){
    if(c.action==Action::None)return true;
    if(c.action==Action::Stop){
        // A very quick release can overtake a start within the same cycle.
        // Retire its press number without ever beginning that motion.
        if(o.state==State::Idle&&c.token&&c.token==o.token+1)o.token=c.token;
        stop(Reason::Released,false);return true;
    }
    if(c.action==Action::Lost){stop(Reason::Link,true);return true;}
    if(!valid(c)||c.issued>now||now-c.issued>=silence)return false;
    if(c.action==Action::Start){
        if(!settled()||c.token!=o.token+1||c.sequence!=1)return false;
        if(c.frame==Frame::Point){
            if(!geometry_ok(o.target)||!geometry_ok(c.goal)||PointProfile(o.target,c).duration>=max_hold*1e-6)return false;
            point_time=0.;
        }
        if(c.frame==Frame::Program){
            if(!geometry_ok(o.target)||peak(c.program->start()-o.target)>.0001||c.program->duration()>=max_hold*1e-6)return false;
            point_time=0.;program_rate=1.;
        }
        // Offline review only. Never initiate an escape or change the requested direction.
        vertical_retreat=false;
        if(c.frame!=Frame::Point&&c.frame!=Frame::Program&&!geometry_ok(o.target)){
            if(!geometry_feedback_ok(o.target))return false;
            if(c.frame!=Frame::Base||c.axis!=2||c.sign!=1||c.preset||
               !geometry_transition_ok(o.target,o.target,true)){
                // An inhibited press must not enter Settling or write even a
                // stationary target. Retire its token like a directional stop.
                held=c;o.token=c.token;o.reason=Reason::Limit;
                return true;
            }
            vertical_retreat=true;
        }
        origin=o.target;began=now;o.token=c.token;o.state=State::Moving;o.reason=Reason::None;
        jog_ceiling=joint_rate*max_speed;
        if(c.frame==Frame::Base||c.frame==Frame::Tool)start_pose=tcp(origin);
    }else if(c.action==Action::Continue){
        // A direction-limited gesture has finished. Late renewals must not
        // restart it; only a new press token may request another direction.
        if(o.state!=State::Moving&&(o.reason==Reason::Limit||o.reason==Reason::Singular)&&
           c.token==held.token&&c.frame==held.frame&&c.axis==held.axis&&c.sign==held.sign&&
           c.preset==held.preset)return true;
        if(c.frame==Frame::Program){
            if(held.frame!=Frame::Program||held.token!=c.token||held.program!=c.program||
               held.program_id!=c.program_id)return false;
            if(o.state!=State::Moving&&o.reason==Reason::Released)return true;
        }
        if(c.frame==Frame::Point){
            if(held.frame!=Frame::Point||held.speed!=c.speed||held.token!=c.token||
               !(held.goal-c.goal).isZero(0))return false;
            // A final renewal can already be in flight when the endpoint is
            // reached. It must neither restart nor extend the completed move.
            if(o.state!=State::Moving&&o.reason==Reason::Released)return true;
        }
        // Keepalives already in flight when the simulated stroke ends must
        // never turn a completed step into a new movement.
        if(held.preset&&held.preset==c.preset&&c.token==held.token&&
           o.state!=State::Moving&&o.reason==Reason::Released)return true;
        if(o.state!=State::Moving||c.token!=held.token||c.sequence!=held.sequence+1||
          c.issued<=held.issued||c.frame!=held.frame||c.sign!=held.sign||c.axis!=held.axis||c.preset!=held.preset)return false;
    }else return false;
    held=c;
    if(vertical_retreat)held.speed=1; // latch the lowest setting for the entire manual press
    return true;
}
bool Controller::integrate(const Input& in,double step){
    Q desired=Q::Zero();
    const bool point=held.frame==Frame::Point,program=held.frame==Frame::Program;
    const bool planned=point||program;
    // Finish this press as soon as the normal clearance has been regained.
    // A continued hold must never fall through to the normal speed override.
    if(vertical_retreat&&o.state==State::Moving&&geometry_ok(o.target))
        stop(Reason::Limit,false);
    if(o.state==State::Moving&&!planned&&!velocity(o.target,held,start_pose,desired))stop(Reason::Singular,false);
    if(o.state!=State::Moving)desired.setZero();
    const Q before=o.velocity;
    if(o.state==State::Moving&&!planned){
        // Keep 20% headroom for delayed feedback during the ramp. Latch the
        // ceiling for this press so catching up cannot cause a speed surge.
        // follows() has already checked the full 6D history and hard bound.
        const double lag=peak(in.measured-o.target);
        if(lag>=.80*absolute_error){
            const double trim=lag>=.88*absolute_error?accel*step:0.;
            jog_ceiling=std::min(jog_ceiling,std::max(0.,peak(before)-trim));
        }
        const double rate=peak(desired);
        if(rate>jog_ceiling)desired*=jog_ceiling/rate;
    }
    const double stop_slope=planned?accel:jog_decel;
    Q v=approach(before,desired,step,o.state==State::Braking?stop_slope:accel);
    if(o.state==State::Moving&&!planned&&held.frame!=Frame::Joint&&
       !tcp_step(start_pose,held,o.target,before,desired,step,v)){
        stop(Reason::Singular,false);
        v=approach(before,Q::Zero(),step,stop_slope);
    }
    Q next=o.target+(before+v)*(.5*step);
    bool arrived=false;
    if(planned&&o.state==State::Moving){
        // Advance only by the fresh cycle budget, never by elapsed wall time.
        if(program){
            // Dilation of a single path clock keeps all six axes on the same
            // Hermite curve. Never catch up missed time or relax follows().
            const double lag=peak(in.measured-o.target);
            double requested=program_rate;
            if(lag>.72*absolute_error)
                requested=std::max(.35,program_rate-2.*step);
            else if(lag<.55*absolute_error)
                requested=std::min(1.,program_rate+.15*step);
            // Bound the rate change by actual per-axis acceleration, including
            // the curve's own acceleration. At unchanged clock speed the
            // validated curve needs at most its original acceleration.
            double advance=0.;
            for(int trial=0;trial<=6;++trial){
                if(trial==6)requested=program_rate;
                advance=.5*(program_rate+requested)*step;
                arrived=held.program->sample(point_time+advance,next,v);
                v*=requested;
                if(requested==program_rate||peak(v-before)<=accel*step)break;
                requested=.5*(requested+program_rate);
            }
            point_time+=advance;
            program_rate=requested;
        }else{
            point_time+=step;
            arrived=PointProfile(origin,held).sample(origin,held,point_time,next,v);
        }
        if(arrived)stop(Reason::Released,false);
    }
    if(o.state==State::Moving){
        // With proportional deceleration the braking path is a straight joint
        // segment. Check the midpoint and endpoint before accepting a new rate.
        Q finish=braking_travel(v);
        if(point&&peak(finish)>peak(held.goal-next))finish=held.goal-next;
        const bool limit=(planned?(!geometry_ok(next+finish)||!geometry_ok(next+.5*finish)):
            (!geometry_transition_ok(o.target,next,vertical_retreat)||
             !geometry_transition_ok(next,next+.5*finish,vertical_retreat)||
             !geometry_transition_ok(next+.5*finish,next+finish,vertical_retreat)))||
             !quantized_geometry_ok(next+.5*finish)||!quantized_geometry_ok(next+finish);
        if(limit||(held.preset&&stroke_end(held,origin,next+finish))){
            stop(limit?Reason::Limit:Reason::Released,false);
            v=approach(before,Q::Zero(),step,stop_slope);
            next=o.target+(before+v)*(.5*step);
        }
    }
    // If a release coincides with the last fraction of the final ramp,
    // integrate only until velocity reaches zero instead of passing the goal.
    if(!arrived&&o.state==State::Braking&&v.isZero(0))
        next=o.target+before*(.5*peak(before)/stop_slope);
    if(planned?!geometry_ok(next):!geometry_transition_ok(o.target,next,vertical_retreat)){
        fault(Reason::Geometry);return false;
    }
    // Commands are absolute encoder counts. Their rounding does not accumulate
    // with time; tiny clearance fluctuations must not forbid a valid retreat.
    // Still reject overlap at the actual quantized command, not just the float.
    if(!quantized_geometry_ok(next)){
        fault(Reason::Geometry);return false;
    }
    o.target=next;o.velocity=v;issued_motion=true;
    if(o.state==State::Braking&&v.isZero(0)){
        o.state=State::Settling;settling=in.now;quiet=0;
    }
    return true;
}
const Output& Controller::tick(const Input& in,const Command& c){
    if(o.state==State::Fault)return o;
    if(!in.feedback_valid||!in.measured.allFinite()||in.sampled>in.now||
        in.now-in.sampled>3000||(last&&(in.now<=last||in.sampled<=last_sample))){
        fault(Reason::Feedback);return o;
    }
    if(!in.manual_permit||!in.drive_ready){fault(Reason::Interlock);return o;}
    if(!in.target_valid||!in.previous_target.allFinite()){fault(Reason::Unsynced);return o;}
    if(last&&in.now-last>3000){fault(Reason::Deadline);return o;}
    if(o.state==State::Sync){
        if(peak(in.measured-in.previous_target)>.00010||c.action!=Action::None){
            fault(Reason::Unsynced);return o;
        }
        if(!geometry_feedback_ok(in.measured)||!geometry_feedback_ok(in.previous_target)){
            fault(Reason::Geometry);return o;
        }
        // The present hardware target is only a consistency check, never the origin.
        o.target=in.measured;
        idle_synced_target=in.previous_target;
        o.state=State::Idle;
    }
    // Idle publishes no target. Check that the PDO has not been changed since
    // synchronization; do not accidentally tighten the accepted encoder/PDO
    // difference from 8 counts to 2 before our first actual target write.
    if(peak(in.previous_target-(issued_motion?o.target:idle_synced_target))>.000025){
        fault(Reason::Unsynced);return o;
    }
    // Geometry is checked at the measured pose, independently of lag matching.
    // Tracking requires proximity to ONE complete issued six-axis target;
    // independently mixing per-axis extrema would admit poses never commanded.
    if(!geometry_feedback_ok(in.measured)){fault(Reason::Geometry);return o;}
    if(!follows(in)){fault(Reason::Following);return o;}
    if(peak(in.measured-o.target)<.00010){
        const Q low=quiet?quiet_low.cwiseMin(in.measured):in.measured;
        const Q high=quiet?quiet_high.cwiseMax(in.measured):in.measured;
        constexpr double four_counts=4.*2.*pi/counts_per_turn;
        // Keep a complete stable window, not merely a small adjacent-sample
        // delta. The tiny tolerance only absorbs encoder-to-radian roundoff.
        if(!quiet||peak(high-low)>four_counts+1e-12){
            quiet_low=quiet_high=in.measured;quiet=1;
            still_since=in.now;first_still_sample=in.sampled;
        }else{
            quiet_low=low;quiet_high=high;quiet=std::min(quiet+1,100);
        }
    }else quiet=0;
    // Never take a full 1 ms step on a shorter sample or a catch-up callback.
    // A late callback cannot earn an extra step either.
    const double step=last?std::min(dt,std::min(in.now-last,in.sampled-last_sample)*1e-6):dt;
    last=in.now;last_sample=in.sampled;o.target_valid=true;
    // Expiry precedes parsing. A late heartbeat never extends an expired press.
    if(o.state==State::Moving){
        if(in.now-held.issued>=silence)stop(Reason::Timeout,true);
        else if(in.now-began>=max_hold)stop(Reason::Expired,true);
    }
    if(c.action==Action::Start&&(c.frame==Frame::Point||c.frame==Frame::Program)&&
       !geometry_ok(in.measured)){
        fault(Reason::Geometry);return o;
    }
    if(!accept(c,in.now)){
        if(o.state==State::Idle){fault(Reason::Protocol);return o;}
        stop(Reason::Protocol,true);
    }
    if(o.state==State::Moving||o.state==State::Braking)integrate(in,step);
    else if(o.state==State::Settling){
        if(quiet_window()){
            if(latch)fault(o.reason);
            else o.state=State::Idle;
        }else if(in.now-settling>2000000)fault(Reason::Settle);
    }
    return o;
}
}
