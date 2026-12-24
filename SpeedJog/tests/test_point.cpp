// Synthetic encoder samples and anonymous local socket pair. No bus or driver.
#include "../../AxisJog/roscomm.hpp"
#include "../../AxisJog/field.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <sys/socket.h>
#include <unistd.h>

namespace {
using namespace jog;
using jog::Action;
double peak(const Q& q){return q.cwiseAbs().maxCoeff();}
Q initial(){return Eigen::Map<const Q>(spec::home);}
Q delta(){Q d;d<<.09,-.06,.033,-.005,0.,-.081;return d;}
JogFrame packet(const Q& goal,Time t,Time seq,int speed=10){
    auto raw=[&](int i){return int32_t(std::lround(goal(i)*1e6));};
    return {{60,point_type,2,speed},1,seq,t,raw(0),raw(1),raw(2),raw(3),raw(4),raw(5)};
}
Command decode(const JogFrame& f,bool valid=true){
    Decoder d;Command c;
    auto data=reinterpret_cast<const char*>(&f);
    assert(d.push(data,19,c)==19&&c.action==Action::None);
    assert(d.push(data+19,45,c)==45&&d.invalid!=valid);
    return c;
}
struct Rig {
    Controller c;
    Input in;
    Command held;
    Rig(){
        in.now=1000000;in.measured=in.previous_target=initial();
        in.feedback_valid=in.target_valid=in.manual_permit=in.drive_ready=true;
        for(int i=0;i<25;++i)tick();
        assert(c.settled());
    }
    Output tick(const Command& cmd={},int us=1000){
        const Output before=c.status();
        in.sampled=in.now+=us;
        const auto out=c.tick(in,cmd);
        if(out.target_valid){
            assert(peak(out.velocity-before.velocity)<=accel*std::min(dt,us*1e-6)+1e-12);
            assert(peak(out.velocity)<=max_speed*joint_rate+1e-12);
            std::int32_t counts[6];assert(as_counts(out.target,counts));
            in.measured=in.previous_target=measured_radians(counts);
        }
        return out;
    }
    Output begin(const Q& goal,int speed=10){
        held=decode(packet(goal,in.now+1000,1,speed));return tick(held);
    }
    Output renew(int us=1000){
        held.action=Action::Continue;held.issued=in.now+us;++held.sequence;return tick(held,us);
    }
};
void complete(double scale,int speed){
    Rig r;
    const Q from=r.c.status().target;
    auto out=r.begin(from+delta()*scale,speed);
    const Q d=r.held.goal-from;
    double progress=0.;
    for(int i=0;i<12000&&out.state==State::Moving;++i){
        const double fraction=(out.target(0)-from(0))/d(0);
        assert(fraction>=progress-1e-12&&fraction<=1.+1e-12);
        assert(peak(out.target-from-fraction*d)<1e-12);
        assert(peak(out.velocity)<=speed*joint_rate+1e-12);
        progress=fraction;
        const int us=i%5==0?650:(i%3==0?1300:1000);
        out=r.in.now-r.held.issued>=40000?r.renew(us):r.tick({},us);
    }
    assert(out.state==State::Settling&&out.reason==Reason::Released&&out.velocity.isZero(0));
    assert((out.target-r.held.goal).isZero(0));
    for(int i=0;i<25;++i)out=i==1?r.renew():r.tick();
    assert(r.c.settled()&&out.token==1&&out.state==State::Idle);
    out=r.renew();assert(out.state==State::Idle&&(out.target-r.held.goal).isZero(0));
}
void interrupted(int kind){
    Rig r;
    auto out=r.begin(initial()+delta());
    for(int i=0;i<235;++i)out=i%40? r.tick():r.renew();
    assert(out.state==State::Moving&&peak(out.velocity)>.03);
    Command cmd{};
    Reason expected=Reason::Released;
    if(kind==0)cmd.action=Action::Stop;
    if(kind==1){cmd.action=Action::Lost;expected=Reason::Link;}
    if(kind==2||kind==3){
        cmd=r.held;cmd.issued=r.in.now+1000;++cmd.sequence;
        if(kind==2)cmd.goal(4)+=.000001;else --cmd.speed;
        expected=Reason::Protocol;
    }
    if(kind==4)expected=Reason::Timeout;
    out=r.tick(cmd);
    while(out.state==State::Moving&&r.in.now-r.held.issued<=silence)out=r.tick();
    assert(out.state==State::Braking&&out.reason==expected);
    for(int i=0;i<1200&&out.state==State::Braking;++i){
        const Q v=out.velocity;
        out=r.tick();
        assert(peak(out.velocity)<=peak(v));
        for(int j=0;j<6;++j)assert(v(j)*out.velocity(j)>=-1e-15);
    }
    assert(out.state==State::Settling&&out.target(0)<r.held.goal(0)-.01);
    for(int i=0;i<25;++i)out=r.tick();
    assert(out.reason==expected);
    assert(out.state==(kind==0?State::Idle:State::Fault));
}
void field_arrival(){
    int ends[2];
    assert(!socketpair(AF_UNIX,SOCK_SEQPACKET,0,ends));
    auto *field=axis_field_open(ends[0]);assert(field);
    axis_feedback s{};axis_output out{};
    s.feedback_valid=s.target_synced=s.drives_ready=s.manual_permit=1;
    assert(as_counts(initial(),s.actual));
    std::copy_n(s.actual,6,s.previous);
    Time echo=0;
    auto cycle=[&](){
        s.measured_us=s.monotonic_us+=1000;
        assert(axis_field_step(field,&s,&out));
        axis_field_publish(field,&s,&out);
        std::copy_n(out.next,6,s.actual);std::copy_n(out.next,6,s.previous);
        assert(axis_field_io(field));
        char buf[104];const auto n=recv(ends[1],buf,sizeof buf,MSG_DONTWAIT);
        if(n>=0){assert(n==104);std::memcpy(&echo,buf,sizeof echo);}
    };
    for(int i=0;i<25;++i)cycle();
    assert(out.stationary&&echo);
    Q goal=initial();goal(1)+=.0001;
    const auto start=packet(goal,echo,1);
    assert(send(ends[1],&start,sizeof start,0)==64&&axis_field_io(field));
    cycle();assert(out.state==int(State::Moving));
    const auto late=packet(goal,echo,2);
    for(int i=0;i<90&&out.state==int(State::Moving);++i)cycle();
    assert(out.state==int(State::Settling));
    assert(send(ends[1],&late,sizeof late,0)==64&&axis_field_io(field));
    for(int i=0;i<25;++i)cycle();
    assert(out.stationary&&out.state==int(State::Idle)&&out.press==1);
    // A release received after step, before commit, cancels the new token.
    auto second=packet(initial()+delta(),echo,1);second.token=2;
    assert(send(ends[1],&second,sizeof second,0)==64&&axis_field_io(field));
    s.measured_us=s.monotonic_us+=1000;
    assert(axis_field_step(field,&s,&out)&&out.state==int(State::Moving));
    JogFrame stop{};stop.header={60,command_type,2,0};stop.token=2;stop.action=int(Action::Stop);
    assert(send(ends[1],&stop,sizeof stop,0)==64&&axis_field_io(field));
    assert(!axis_field_motion_current(field)&&axis_field_cancel_step(field,&s,&out));
    assert(out.stationary&&out.press==2&&out.state==int(State::Idle));
    assert(std::equal(out.next,out.next+6,s.previous));
    axis_field_publish(field,&s,&out);
    axis_field_close(field);close(ends[0]);close(ends[1]);
}
}
int main(){
    using namespace jog;
    using jog::Action;
    Eigen::internal::set_is_malloc_allowed(false);
    for(int word:{3,4}){
        auto f=packet(initial(),100,1);f.action=word;
        const auto c=decode(f);
        assert(c.frame==Frame::Point&&c.action==Action::Start&&c.goal(0)==word*1e-6);
    }
    for(int speed:{0,21})assert(decode(packet(initial(),100,1,speed),false).action==Action::Lost);
    assert(decode(packet(initial(),100,0),false).action==Action::Lost);
    auto forged=packet(initial(),100,1);forged.header={60,command_type,2,0};
    forged.frame=int(Frame::Point);forged.action=1;forged.reserved=0;
    assert(decode(forged,false).action==Action::Lost);
    Rig invalid;
    Q bad=initial();bad(2)=spec::limits[2];
    assert(invalid.begin(bad).state==State::Fault);
    assert((invalid.c.status().target-initial()).isZero(0));
    Rig frozen;
    auto out=frozen.begin(initial()+delta());
    for(int i=0;i<350&&out.state==State::Moving;++i){
        frozen.in.measured=initial();
        out=i%40?frozen.tick():frozen.renew();
    }
    assert(!out.target_valid&&out.state==State::Fault&&out.reason==Reason::Following);
    complete(.05,10);complete(1.,10);complete(1.,1);complete(-1.,5);
    for(int k=0;k<5;++k)interrupted(k);
    field_arrival();
    Eigen::internal::set_is_malloc_allowed(true);
    std::puts("PASS held MoveJ: 64-byte framing, triangle/trapezoid, variable cycles, exact stop, release, link, expiry, immutable goal and speed, late keep, checkpoint, frozen feedback, no Eigen heap");
}
