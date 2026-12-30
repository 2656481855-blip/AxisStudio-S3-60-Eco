// Offline only. The feedback delay is synthetic; it is not a measurement of
// the deployed drives. Targets/encoder quantization use the current core.
#include "../../AxisJog/roscomm.hpp"
#include "../../AxisJog/program.hpp"
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {
using Counts=std::array<std::int32_t,6>;
constexpr Counts initial={-97103,-134316,-20092,-184707,196649,-311624};
struct Record {jog::Time at;Counts q;};
struct Rig {
    jog::CyclicTask task;
    jog::ServoSample input{},last_input{};
    jog::ServoResult out{};
    jog::Command held{},last_command{};
    std::vector<Record> issued;
    std::array<int,6> delay{};
    bool frozen=false,override_actual=false;
    Counts frozen_at{},override_at{};
    double max_current_error=0;
    explicit Rig(int delay_ms=0,Counts start=initial){
        delay.fill(delay_ms);issued.reserve(12000);issued.push_back({0,start});
        std::copy(start.begin(),start.end(),input.target);
        input.now_us=1000000;input.valid=input.synchronized=input.permitted=input.enabled=true;
        for(int i=0;i<25;++i)tick();
        assert(task.controller.settled());
    }
    std::int32_t delayed(int axis,jog::Time at)const{
        for(auto i=issued.rbegin();i!=issued.rend();++i)if(i->at<=at)return i->q[axis];
        return issued.front().q[axis];
    }
    const jog::Output& tick(const jog::Command& c={}){
        input.sample_us=input.now_us+=1000;
        for(int j=0;j<6;++j){
            input.actual[j]=override_actual?override_at[j]:frozen?frozen_at[j]:
                delayed(j,input.now_us-jog::Time(delay[j])*1000);
        }
        const auto measured=jog::measured_radians(input.actual);
        if(task.controller.status().target_valid)
            max_current_error=std::max(max_current_error,(measured-task.controller.status().target).cwiseAbs().maxCoeff());
        last_input=input;last_command=c;
        Eigen::internal::set_is_malloc_allowed(false);
        out=task.cycle(input,c);
        Eigen::internal::set_is_malloc_allowed(true);
        if(out.valid)std::copy_n(out.next,6,input.target);
        Counts q{};std::copy_n(input.target,6,q.begin());issued.push_back({input.now_us,q});
        return out.state;
    }
    void begin(jog::Frame frame,int axis,int sign,int speed=10){
        held={jog::Action::Start,frame,axis,sign,speed,task.controller.status().token+1,1,input.now_us+1000,0};
        tick(held);assert(out.state.state==jog::State::Moving);
    }
    void moving_tick(){
        if(input.now_us-held.issued>=40000){
            held.action=jog::Action::Continue;++held.sequence;held.issued=input.now_us+1000;tick(held);
        }else tick();
    }
    bool run(int n){
        while(n--){moving_tick();if(out.state.state!=jog::State::Moving)return false;}
        return true;
    }
    void release(){jog::Command c{};c.action=jog::Action::Stop;c.token=held.token;tick(c);}
    bool finish(){
        release();
        for(int i=0;i<3100&&out.state.state!=jog::State::Idle&&out.state.state!=jog::State::Fault;++i)tick();
        return out.state.state==jog::State::Idle;
    }
};
}

int main(){
    using jog::Frame;using jog::State;using jog::Reason;
    assert(jog::tracking_window==100000);
    // Three simultaneous axes with a 4 s triangular velocity profile.
    // Delay is simulated; the controller still sees the real quantized PDO.
    for(int delay:{20,60,90,-1}){
        Rig r(delay<0?20:delay);
        jog::Program path(123,81);
        const auto origin=r.task.controller.status().target;
        jog::Q a=jog::Q::Zero();a[0]=-.17;a[1]=-.015;a[2]=-.012;
        for(unsigned i=0;i<=80;++i){
            const double t=i*.05,u=std::min(t,4.-t);
            assert(path.append({i*50000,origin+a*(t<=2?.5*u*u:4.-.5*u*u),a*u}));
        }
        assert(path.finish());
        r.held={jog::Action::Start,Frame::Program,0,0,jog::max_speed,1,1,r.input.now_us+1000,0};
        r.held.program=&path;r.held.program_id=path.id();r.tick(r.held);
        double fastest=0,elapsed=0;
        for(int i=1;i<13000&&r.out.state.state==State::Moving;++i){
            const auto prev=r.out.state.velocity;
            if(delay<0&&i==1300){
                std::copy_n(r.input.actual,6,r.frozen_at.begin());r.frozen=true;
            }
            r.moving_tick();
            if(r.out.state.state==State::Fault)break;
            const auto &v=r.out.state.velocity;
            assert((v-prev).cwiseAbs().maxCoeff()<=jog::dt*jog::accel+1e-9);
            assert(v[0]<=1e-12);
            fastest=std::max(fastest,std::abs(v[0]));
            const auto delta=r.out.state.target-origin;
            assert((delta-a*(delta[0]/a[0])).cwiseAbs().maxCoeff()<1e-9);
            elapsed=(i+1)*jog::dt;
        }
        if(delay<0){
            assert(r.out.state.state==State::Fault&&r.out.state.reason==Reason::Following);
            continue;
        }
        std::printf("program delay=%d ms peak=%.2f deg/s error=%.3f deg duration=%.3f s state=%d reason=%d\n",
            delay,fastest/jog::joint_rate,r.max_current_error/jog::joint_rate,elapsed,
            int(r.out.state.state),int(r.out.state.reason));std::fflush(stdout);
        assert(r.out.state.state==State::Settling);
        assert((r.out.state.target-path.goal()).isZero(1e-10));
        if(delay==20)assert(fastest>.339&&elapsed<4.01);
        for(int i=0;i<150;++i)r.tick();
        assert(r.out.state.state==State::Idle);
    }
    // Start at the two recorded J1 fault poses. Actual delays are unknown.
    for(int sign:{-1,1})for(int delay:{20,50,60,75,90,100}){
        const Counts q=sign>0?Counts{-72537,-97115,62276,-116608,186970,-274722}:
                              Counts{-73579,-97114,62275,-116607,186970,-274721};
        Rig r(delay,q);r.begin(Frame::Joint,0,sign,20);
        assert(r.run(2100));
        const double rate=std::abs(r.out.state.velocity(0))/jog::joint_rate;
        assert(rate>7.&&rate<=20.000001);
        if(delay==20)assert(rate>19.99);
        // The following bound is now sized for the 45 deg/s ceiling
        // (45 deg/s x 100 ms + 2 mrad), so a 20 deg/s command reaches full
        // speed even at 100 ms simulated feedback delay.
        assert(rate>19.);
        assert(r.run(250));
        assert(std::abs(r.out.state.velocity(0))/jog::joint_rate<=rate+1e-7);
        const auto t=r.input.now_us;
        r.release();
        assert(r.out.state.state==State::Braking);
        while(r.out.state.state==State::Braking){
            assert(r.input.now_us-t<437000);r.tick();
        }
        assert(r.out.state.state==State::Settling);
        const auto brake=(r.input.now_us-t)/1000;
        for(int i=0;i<150;++i)r.tick();
        assert(r.out.state.state==State::Idle&&r.out.state.reason==Reason::Released);
        assert(r.max_current_error<=45*jog::joint_rate*.1+.002);
        if(sign>0)std::printf("J1 delay=%d ms speed=%.2f peak_error=%.3f deg brake=%d ms\n",
            delay,rate,r.max_current_error/jog::joint_rate,int(brake));
    }
    {
        Rig r(20);r.begin(Frame::Joint,0,-1,20);assert(r.run(1800));
        std::copy_n(r.input.actual,6,r.frozen_at.begin());r.frozen=true;
        assert(!r.run(100)&&r.out.state.state==State::Fault&&r.out.state.reason==Reason::Following);
    }
    int long_joint=0,tcp=0;
    for(int delay:{20,50,90})for(int sign:{-1,1}){
        Rig r(delay);r.begin(Frame::Joint,0,sign);assert(r.run(3000));
        assert(r.max_current_error>.002); // the removed instantaneous test fails here
        assert(r.finish());assert(r.out.state.reason==Reason::Released);++long_joint;
        // A fresh token is required; the prior gesture does not restart itself.
        const auto held=r.out.state.target;for(int i=0;i<30;++i)r.tick();
        assert((r.out.state.target-held).isZero(0));
        r.begin(Frame::Joint,0,-sign,1);assert(r.run(100));assert(r.finish());
    }
    for(int delay:{20,50,90})for(auto frame:{Frame::Base,Frame::Tool})
    for(int axis=0;axis<6;++axis)for(int sign:{-1,1})for(int speed:{1,10}){
        Rig r(delay);r.begin(frame,axis,sign,speed);
        assert(r.run(600));assert(r.finish());++tcp;
    }
    {
        Rig r(90);r.begin(Frame::Joint,5,1);assert(r.run(1200));
        r.held.speed=1;r.held.action=jog::Action::Continue;++r.held.sequence;
        r.held.issued=r.input.now_us+1000;r.tick(r.held);
        assert(r.run(1200));r.held.speed=10;
        assert(r.run(1200));assert(r.finish()); // acceleration/deceleration history
    }
    {
        Rig r;r.begin(Frame::Joint,0,1);assert(r.run(1200));
        std::copy_n(r.input.actual,6,r.frozen_at.begin());r.frozen=true;
        int elapsed=0;
        while(r.out.state.state==State::Moving&&elapsed<200){r.moving_tick();++elapsed;}
        assert(r.out.state.state==State::Fault&&r.out.state.reason==Reason::Following);
        // At full speed the 100 ms historical window plus .002 rad tolerance
        // allows about 111.46 ms of frozen feedback, not exactly 100 ms.
        assert(elapsed>=100&&elapsed<=114);
    }
    {
        Rig r;r.begin(Frame::Joint,0,1);assert(r.run(1200));
        std::copy_n(r.input.actual,6,r.override_at.begin());
        r.override_at[1]+=200;r.override_actual=true;r.moving_tick();
        assert(r.out.state.state==State::Fault&&r.out.state.reason==Reason::Following);
    }
    {
        Rig r;r.begin(Frame::Joint,0,1);assert(r.run(1200));
        std::copy_n(r.input.actual,6,r.override_at.begin());r.override_actual=true;
        int elapsed=0;
        while(r.out.state.state==State::Moving&&elapsed<100){
            r.override_at[0]+=15; // encoder sign is opposite commanded J1 travel
            r.moving_tick();++elapsed;
        }
        assert(elapsed<60&&r.out.state.state==State::Fault&&r.out.state.reason==Reason::Following);
    }
    {
        Rig r;r.begin(Frame::Joint,5,1);assert(r.run(1200));r.release();
        while(r.out.state.state==State::Braking)r.tick();
        assert(r.out.state.state==State::Settling);
        std::copy_n(r.input.target,6,r.override_at.begin());
        r.override_at[5]+=208; // ~.00249 rad behind, initially near a braking sample
        r.override_actual=true;r.tick();assert(r.out.state.state==State::Settling);
        int elapsed=1;
        while(r.out.state.state==State::Settling&&elapsed<110){r.tick();++elapsed;}
        assert(elapsed<=101&&r.out.state.state==State::Fault&&r.out.state.reason==Reason::Following);
    }
    {
        Rig r(190);r.begin(Frame::Joint,5,1,1);assert(r.run(1500));assert(r.finish());
        // A >100 ms physical lag can still lie within .002 rad of a recent
        // target at low speed. The guarantee is a timed spatial envelope.
        Rig fast(130);fast.begin(Frame::Joint,5,1);
        assert(!fast.run(1800));
        assert(fast.out.state.state==State::Fault&&fast.out.state.reason==Reason::Following);
    }
    {
        Rig r(50);r.begin(Frame::Joint,0,1);assert(r.run(1400));
        const auto checkpoint=r.task;r.tick();
        auto restored=checkpoint;
        Eigen::internal::set_is_malloc_allowed(false);
        const auto replay=restored.cycle(r.last_input,r.last_command);
        Eigen::internal::set_is_malloc_allowed(true);
        assert(replay.valid==r.out.valid&&replay.state.state==r.out.state.state);
        assert((replay.state.target-r.out.state.target).isZero(0));
        assert((replay.state.velocity-r.out.state.velocity).isZero(0));
    }
    {
        Rig r;r.begin(Frame::Joint,0,1);assert(r.run(300));assert(r.finish());
        std::copy_n(r.input.target,6,r.override_at.begin());r.override_at[0]+=200;r.override_actual=true;
        r.tick();assert(r.out.state.state==State::Fault&&r.out.state.reason==Reason::Following);
    }
    int differential_ok=0,differential_rejected=0;
    for(auto frame:{Frame::Base,Frame::Tool})for(int axis=0;axis<6;++axis)for(int sign:{-1,1}){
        Rig r;r.delay={20,30,40,50,60,70};r.begin(frame,axis,sign);
        if(r.run(700)&&r.finish())++differential_ok;
        else{
            assert(r.out.state.state==State::Fault&&r.out.state.reason==Reason::Following);
            assert(jog::geometry_ok(jog::measured_radians(r.input.actual)));
            std::printf("Differential-delay rejection: %s axis=%d sign=%d peak_current_error_rad=%.9f\n",
                        frame==Frame::Base?"Base":"Tool",axis,sign,r.max_current_error);
            ++differential_rejected;
        }
    }
    std::printf("PASS following: %d long J1 and %d TCP cases with 20/50/90 ms common delay; stall, reverse, wrong axis, braking history expiry, speed changes, fresh gesture, checkpoint copy; no RT allocation\n",long_joint,tcp);
    std::printf("Differential per-axis delay 20/30/40/50/60/70 ms: accepted=%d rejected_by_full_6D_tolerance=%d (informational, not independent-axis acceptance)\n",differential_ok,differential_rejected);
}
