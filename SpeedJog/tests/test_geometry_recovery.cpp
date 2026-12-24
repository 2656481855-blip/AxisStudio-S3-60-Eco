// Offline regression of the recorded pose that was rejected at the 1 mm
// planning buffer. No network, field socket or drive is opened.
#include "jog.hpp"
#include <algorithm>
#include <array>
#include <cassert>
#include <cstdio>
using namespace jog;
namespace {
constexpr std::array<std::int32_t,6> recorded={-92059,-65505,117710,-107754,182242,-274151};
struct Rig {
    Controller c;Input in;Command held{};
    explicit Rig(const Q& q){
        in.measured=in.previous_target=q;in.now=1000000;
        in.feedback_valid=in.target_valid=in.manual_permit=in.drive_ready=true;
        for(int i=0;i<25;++i)tick();
        assert(c.settled());
    }
    Output tick(Command command={}){
        in.sampled=in.now+=1000;
        const auto before=c.status();const Output out=c.tick(in,command);
        assert(out.state!=State::Fault);
        assert((out.velocity-before.velocity).cwiseAbs().maxCoeff()<=(out.state==State::Braking||out.state==State::Settling?jog_decel:accel)*dt+1e-12);
        if(out.target_valid){
            std::int32_t counts[6];assert(as_counts(out.target,counts));
            in.measured=in.previous_target=measured_radians(counts);
            assert(geometry_feedback_ok(in.measured));
        }
        return out;
    }
    Output start(Frame frame,int axis,int sign,int speed){
        held={Action::Start,frame,axis,sign,speed,c.status().token+1,1,in.now+1000};
        return tick(held);
    }
    Output renew(){held.action=Action::Continue;++held.sequence;held.issued=in.now+1000;return tick(held);}
    void finish(){
        Command stop{};stop.action=Action::Stop;stop.token=held.token;tick(stop);
        for(int i=0;i<1100&&!c.settled();++i)tick();
        assert(c.settled());
    }
};
}
int main(){
    const Q q=measured_radians(recorded.data());
    assert(!geometry_ok(q)&&geometry_feedback_ok(q));
    assert(geometry_transition_ok(q,q));
    Q away=q,toward=q;away(4)+=.00001;toward(4)-=.00001;
    assert(geometry_transition_ok(q,away));
    assert(!geometry_transition_ok(q,toward));
    // A buffer that was already cleared cannot be entered again.
    away(4)+=.002;assert(geometry_ok(away));
    assert(!geometry_transition_ok(away,q));
    Q overlap=q;overlap(4)-=.2;
    assert(!geometry_feedback_ok(overlap));
    Input invalid{};invalid.measured=invalid.previous_target=overlap;
    invalid.now=invalid.sampled=1000;
    invalid.feedback_valid=invalid.target_valid=invalid.manual_permit=invalid.drive_ready=true;
    Controller bad;
    assert(bad.tick(invalid).reason==Reason::Geometry);
    int moved=0,limited=0;
    Eigen::internal::set_is_malloc_allowed(false);
    for(auto frame:{Frame::Joint,Frame::Base,Frame::Tool})
    for(int axis=0;axis<(frame==Frame::Joint?6:3);++axis)
    for(int sign:{-1,1})for(int speed:{1,10}){
        Rig r(q);auto out=r.start(frame,axis,sign,speed);
        for(int n=1;n<300;++n)out=n%40?r.tick():r.renew();
        if(out.state==State::Moving){
            assert((out.target-q).norm()>1e-5);++moved;
        }else{
            assert(out.state==State::Idle&&out.reason==Reason::Limit);++limited;
            const auto stopped=out.target;
            // Repeated old-token heartbeats cannot restart a limited press.
            for(int n=0;n<50;++n)r.renew();
            assert((r.c.status().target-stopped).isZero(0));
        }
        r.finish();
        // The same controller accepts another explicit gesture after the stop.
        out=r.start(Frame::Joint,4,1,1);
        assert(out.state==State::Moving);
        r.finish();
    }
    Eigen::internal::set_is_malloc_allowed(true);
    assert(moved>0&&limited>0&&moved+limited==48);
    // Automatic moves retain strict planning geometry; retreat is manual only.
    Rig point(q);Command cmd{Action::Start,Frame::Point,0,0,1,1,1,point.in.now+1000};
    cmd.goal=away;point.in.now=point.in.sampled+=1000;
    assert(point.c.tick(point.in,cmd).state==State::Fault);
    std::printf("PASS buffer recovery: %d moving / %d direction-limited, recorded pose, "
                "hard overlap, no buffer re-entry, encoder targets, old heartbeat, fresh press, no Eigen heap\n",moved,limited);
}
