// Offline core tests. Synthetic encoder feedback only; no sockets or EtherCAT.
#include "../../AxisJog/roscomm.hpp"
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>

namespace {
constexpr double max_rate=jog::joint_rate*jog::max_speed;
constexpr std::array<std::int32_t,6> start={-101653,-134458,-20473,-184940,196615,-311501};
using Counts=std::array<std::int32_t,6>;
struct Rig {
    jog::CyclicTask task;
    jog::ServoSample sample{};
    jog::ServoResult out{};
    jog::Command held{};
    explicit Rig(bool shoulderClearance=false){
        std::copy(start.begin(),start.end(),sample.actual);
        std::copy(start.begin(),start.end(),sample.target);
        // Leave room for the positive J2 acceleration and full braking arc.
        if(shoulderClearance)sample.target[1]+=int(jog::counts_per_turn/12);
        sample.now_us=1000000;
        sample.valid=sample.synchronized=sample.permitted=sample.enabled=true;
        for(int i=0;i<25;++i)tick();
        assert(task.controller.settled());
    }
    const jog::Output& tick(const jog::Command& command={},const Counts& offset={}){
        sample.sample_us=sample.now_us+=1000;
        for(int j=0;j<6;++j)sample.actual[j]=sample.target[j]+offset[j];
        Eigen::internal::set_is_malloc_allowed(false);
        out=task.cycle(sample,command);
        Eigen::internal::set_is_malloc_allowed(true);
        if(out.valid)std::copy_n(out.next,6,sample.target);
        return out.state;
    }
    void begin(jog::Frame frame,int axis,int sign,int speed){
        held={jog::Action::Start,frame,axis,sign,speed,1,1,sample.now_us+1000,0};
        tick(held);assert(out.state.state==jog::State::Moving);
    }
    void renew(){
        held.action=jog::Action::Continue;++held.sequence;held.issued=sample.now_us+1000;
        tick(held);
    }
    void run(int n){
        while(n--){
            if(sample.now_us-held.issued>=40000)renew();else tick();
            if(out.state.state!=jog::State::Moving)
                std::fprintf(stderr,"frame=%d axis=%d sign=%d speed=%d remaining=%d reason=%d q=%.5f\n",int(held.frame),held.axis,held.sign,held.speed,n,int(out.state.reason),out.state.target(held.axis));
            assert(out.state.state==jog::State::Moving);
            assert(out.state.velocity.cwiseAbs().maxCoeff()<=max_rate+1e-12);
        }
    }
    int release(){
        jog::Command stop{};stop.action=jog::Action::Stop;stop.token=1;
        jog::Q velocity=out.state.velocity;
        int steps=0;
        do{
            tick(steps?jog::Command{}:stop);++steps;
            assert(out.state.state==jog::State::Braking||out.state.state==jog::State::Settling);
            assert((out.state.velocity-velocity).cwiseAbs().maxCoeff()<=jog::jog_decel*jog::dt+1e-12);
            for(int j=0;j<6;++j)assert(out.state.velocity(j)*velocity(j)>=-1e-15);
            velocity=out.state.velocity;
            assert(steps<=437);
        }while(out.state.state==jog::State::Braking);
        assert(out.state.velocity.isZero(0));
        return steps;
    }
    void settling(){begin(jog::Frame::Base,0,1,1);run(50);release();}
};
Counts offset(int n){Counts c{};c[0]=n;return c;}
}

int main(){
    using jog::Frame;using jog::State;using jog::Reason;
    assert(std::abs(jog::joint_rate*jog::max_speed-max_rate)<1e-15);
    assert(jog::accel==.40&&jog::jog_decel==.80&&jog::silence==120000);
    int joint_cases=0,tcp_cases=0;
    for(int axis=0;axis<6;++axis)for(int sign:{-1,1})for(int speed:{1,10,20}){
        Rig r(axis==1&&sign==1&&speed==20);r.begin(Frame::Joint,axis,sign,speed);r.run(speed==20?1750:1000);
        const double expected=sign*jog::joint_rate*speed;
        assert(std::abs(r.out.state.velocity(axis)-expected)<1e-12);
        for(int j=0;j<6;++j)if(j!=axis)assert(r.out.state.velocity(j)==0.);
        if(axis==0&&speed==10){
            const double tcp_speed=(jog::jacobian(r.out.state.target).topRows<3>()*r.out.state.velocity).norm();
            assert(tcp_speed>.02); // joint jog is not clamped by the Cartesian cap
        }
        const auto origin=r.out.state.target;
        const int brake_steps=r.release();
        assert(brake_steps==int(std::ceil(std::abs(expected)/(jog::jog_decel*jog::dt))));
        const double travel=std::abs(r.out.state.target(axis)-origin(axis));
        assert(std::abs(travel-expected*expected/(2*jog::jog_decel))<1e-7);
        for(int i=0;i<20;++i)r.tick();
        assert(r.out.state.state==State::Idle&&r.out.state.reason==Reason::Released);
        ++joint_cases;
    }
    for(auto frame:{Frame::Base,Frame::Tool})for(int axis=0;axis<6;++axis)
    for(int sign:{-1,1})for(int speed:{1,10,20}){
        Rig r;const auto initial=r.out.state.target;
        r.begin(frame,axis,sign,speed);
        const jog::Q twist=jog::jacobian(initial)*r.out.state.velocity;
        const jog::P direction=frame==Frame::Base?jog::P::Unit(axis%3).eval():jog::tcp(initial).r.col(axis%3).eval();
        const jog::P chosen=axis<3?twist.head<3>().eval():twist.tail<3>().eval();
        const jog::P other=axis<3?twist.tail<3>().eval():twist.head<3>().eval();
        assert(sign*chosen.dot(direction)>1e-10);
        assert(chosen.cross(direction).norm()<1e-10&&other.norm()<1e-10);
        assert(twist.head<3>().norm()<=.002*speed+1e-12);
        assert(twist.tail<3>().norm()<=jog::joint_rate*speed+1e-12);
        r.run(300);
        assert((r.out.state.target-initial).cwiseAbs().maxCoeff()>1e-5);
        r.release();for(int i=0;i<20;++i)r.tick();
        assert(r.out.state.state==State::Idle);++tcp_cases;
    }
    {
        Rig r;r.settling();
        const auto held=r.out.state.target;
        for(int i=0;i<20;++i){
            r.tick({},offset(i%2?2:-2));
            assert((r.out.state.target-held).isZero(0));
            if(i<19)assert(r.out.state.state==State::Settling);
        }
        assert(r.out.state.state==State::Idle&&r.task.controller.settled());
    }
    {
        Rig r;r.settling();
        // Each adjacent step is <=1 count and every error is within 7 counts,
        // but the 20-sample peak-to-peak drift exceeds 4 counts: never ready.
        for(int i=0;i<29;++i){r.tick({},offset(-7+i/2));assert(r.out.state.state==State::Settling);}
        for(int i=0;i<20;++i)r.tick();
        assert(r.out.state.state==State::Idle);
    }
    {
        Rig r;r.settling();const auto held=r.out.state.target;
        for(int i=0;i<500;++i){
            r.tick({},offset(12));
            assert(r.out.state.state==State::Settling&&r.out.state.velocity.isZero(0));
            assert((r.out.state.target-held).isZero(0));
        }
        for(int i=0;i<20;++i)r.tick();
        assert(r.out.state.state==State::Idle); // late convergence after old 300 ms
    }
    {
        Rig r;r.settling();const auto held=r.out.state.target;
        for(int i=0;i<2000;++i){
            r.tick({},offset(12));
            assert(r.out.state.state==State::Settling&&r.out.valid);
            assert((r.out.state.target-held).isZero(0)&&r.out.state.velocity.isZero(0));
        }
        r.tick({},offset(12));
        assert(r.out.state.state==State::Fault&&r.out.state.reason==Reason::Settle&&!r.out.valid);
    }
    {
        Rig r;r.settling();r.tick({},offset(200));
        assert(r.out.state.state==State::Fault&&r.out.state.reason==Reason::Following);
    }
    {
        Rig r;r.begin(Frame::Joint,5,1,20);r.run(1750);r.renew();
        assert(std::abs(r.out.state.velocity(5)-jog::joint_rate*20.)<1e-12);
        const auto last_heartbeat=r.held.issued;
        while(r.out.state.state==State::Moving){
            r.tick();
            if(r.sample.now_us-last_heartbeat<jog::silence)assert(r.out.state.state==State::Moving);
        }
        assert(r.sample.now_us-last_heartbeat==jog::silence);
        assert(r.out.state.reason==Reason::Timeout);
        int brake_steps=1;
        while(r.out.state.state==State::Braking){r.tick();++brake_steps;assert(brake_steps<=437);}
        assert(brake_steps==437&&r.out.state.state==State::Settling);
        for(int i=0;i<20;++i)r.tick();
        assert(r.out.state.state==State::Fault&&r.out.state.reason==Reason::Timeout);
    }
    std::printf("PASS TCP speed: cap %d deg/s, %d joint cases at <=20 deg/s, %d Base/Tool direction cases, 437 ms 20 deg/s brake, unchanged 120 ms heartbeat/Following, 4-count stability window, 500 ms convergence and 2001 ms settle fault\n",jog::max_speed,joint_cases,tcp_cases);
}
