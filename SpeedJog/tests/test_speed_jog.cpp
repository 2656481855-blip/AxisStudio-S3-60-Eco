// Offline only: anonymous Unix socket pairs and synthetic PDO samples.
#include "../controller/speed_jog.hpp"
#include "../../AxisJog/roscomm.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cstdio>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace {
struct Wire {
    std::uint64_t t,press;
    std::int32_t state,reason,ready,valid;
    double q[6],xyz[3];
};
static_assert(sizeof(Wire)==104);
struct Rig {
    int peer=-1;
    std::int32_t actual[6]{},previous[6]{},next[6]{};
    std::uint16_t states[6]{0x27,0x27,0x27,0x27,0x27,0x27};
    std::int8_t modes[6]{8,8,8,8,8,8},displays[6]{8,8,8,8,8,8};
    std::uint64_t now=1000000,last_command=0,token=0,sequence=0;
    std::uint64_t delivery_lag=0;
    bool communication=true,initialized=true,keep=false;
    const SpeedJogRuntimeRecovery *recovery=nullptr;
    int writes=0,axis=0,sign=1,frame=int(jog::Frame::Joint);
    Wire wire{};
    Rig(){
        speed_jog_test_reset();
        assert(jog::as_counts(Eigen::Map<const jog::Q>(spec::home),actual));
        std::copy_n(actual,6,previous);
    }
    ~Rig(){
        recovery=nullptr;
        speed_jog_test_before_commit(nullptr);
        speed_jog_test_before_reset_commit(nullptr);
        speed_jog_stop_request();
        step(false);
        speed_jog_test_io();
        assert(!speed_jog_test_busy());
        if(peer>=0)close(peer);
        speed_jog_test_reset();
    }
    bool connect(){
        int pair[2];assert(socketpair(AF_UNIX,SOCK_SEQPACKET,0,pair)==0);
        const bool ok=speed_jog_test_attach(pair[0]);
        if(!ok){close(pair[0]);close(pair[1]);return false;}
        if(peer>=0)close(peer);
        peer=pair[1];wire={};token=sequence=0;keep=false;
        return true;
    }
    void io(){
        speed_jog_test_io();
        if(peer<0)return;
        Wire w{};
        while(recv(peer,&w,sizeof w,MSG_DONTWAIT|MSG_TRUNC)==ssize_t(sizeof w))wire=w;
    }
    void send(jog::Action action){
        jog::JogFrame f{{60,jog::command_type,ROS_COM_TYPE_SRV_REQ,0},
            token,sequence,wire.t,int(action),frame,axis,sign,10,0};
        const auto sent=sendto(peer,&f,sizeof f,MSG_NOSIGNAL,nullptr,0);
        if(sent!=ssize_t(sizeof f))
            std::fprintf(stderr,"send rejected: action=%d state=%d reason=%d token=%llu seq=%llu busy=%d\n",
                int(action),speed_jog_test_state(),speed_jog_test_reason(),
                (unsigned long long)token,(unsigned long long)sequence,int(speed_jog_test_busy()));
        assert(sent==ssize_t(sizeof f));
        last_command=now;
    }
    void start(){
        assert(wire.ready);
        token=wire.press+1;sequence=1;keep=true;
        send(jog::Action::Start);io();
    }
    void release(){keep=false;send(jog::Action::Stop);io();}
    bool step(bool transport=true,bool follow=true){
        if(transport&&keep&&now-last_command>=40000){
            ++sequence;send(jog::Action::Continue);io();
        }
        now+=1000;
        speed_jog_test_set_monotonic_us(now+delivery_lag);
        std::fill_n(next,6,123456789);
        Eigen::internal::set_is_malloc_allowed(false);
        const bool wrote=speed_jog_tick(actual,previous,states,modes,displays,
                                       communication,initialized,now,next,recovery);
        Eigen::internal::set_is_malloc_allowed(true);
        if(wrote){++writes;std::copy_n(next,6,previous);}
        else for(int q:next)assert(q==123456789);
        if(follow)std::copy_n(previous,6,actual);
        if(transport)io();
        return wrote;
    }
    void run(int count){while(count--)step();}
    void warm(){
        assert(connect());run(25);
        if(!wire.ready||!wire.valid)
            std::fprintf(stderr,"warm rejected: state=%d reason=%d actual=[%d,%d,%d,%d,%d,%d]\n",
                speed_jog_test_state(),speed_jog_test_reason(),actual[0],actual[1],actual[2],actual[3],actual[4],actual[5]);
        assert(wire.ready&&wire.valid);
    }
    void reject_sync(){
        assert(connect());previous[0]+=1000;
        assert(!step(false,false));io();
        assert(speed_jog_test_state()==int(jog::State::Fault));
        assert(speed_jog_test_reason()==int(jog::Reason::Unsynced));
        assert(!speed_jog_test_locked()&&!speed_jog_test_busy()&&!writes);
        // Repair only the synthetic PDO discrepancy. Readiness alone must not
        // erase the diagnostic or restore the rejected connection.
        std::copy_n(actual,6,previous);
    }
};
Rig *interleaved=nullptr;
bool cut_link=false;
void withdraw_before_commit(){
    speed_jog_test_before_commit(nullptr);
    interleaved->keep=false;
    if(cut_link)assert(shutdown(interleaved->peer,SHUT_WR)==0);
    else interleaved->send(jog::Action::Stop);
    interleaved->io();
}
std::uint64_t reset_to_cancel=0;
std::uint64_t delayed_reset_time=0;
void cancel_before_reset_commit(){
    speed_jog_test_before_reset_commit(nullptr);
    assert(speed_jog_cancel_reset(reset_to_cancel));
}
void delay_before_reset_commit(){
    speed_jog_test_before_reset_commit(nullptr);
    speed_jog_test_set_monotonic_us(delayed_reset_time);
}
void lock_before_reset_commit(){
    speed_jog_test_before_reset_commit(nullptr);
    speed_jog_stop_request();
}
struct RuntimeRecovery {
    Rig &rig;
    bool allowed=true;
    unsigned permits=0,commits=0;
    std::uint64_t id=0,sample=0;
    SpeedJogRuntimeRecovery hook;
    explicit RuntimeRecovery(Rig &r):rig(r),hook{this,permit,commit}{rig.recovery=&hook;rig.initialized=false;}
    ~RuntimeRecovery(){rig.recovery=nullptr;}
    static bool permit(void *p){auto &s=*static_cast<RuntimeRecovery*>(p);++s.permits;return s.allowed;}
    static void commit(void *p,std::uint64_t sampled){
        auto &s=*static_cast<RuntimeRecovery*>(p);++s.commits;s.sample=sampled;
        // The software unlock already won, but success cannot be observed or
        // another RESET accepted before readiness recovery completes.
        assert(speed_jog_reset_result(s.id)==SpeedJogResetResult::Pending);
        assert(!speed_jog_request_reset(sampled,sampled+300000));
        assert(!speed_jog_cancel_reset(s.id));
        assert(!speed_jog_test_locked());
        s.rig.initialized=true;s.allowed=false;
    }
};
RuntimeRecovery *recovery_to_revoke=nullptr;
void revoke_recovery_before_commit(){
    speed_jog_test_before_reset_commit(nullptr);
    recovery_to_revoke->allowed=false;
}
}

int main(){
    using jog::State;using jog::Reason;using jog::Action;
    // UID zero is rejected before /run is inspected or a socket is opened.
    assert(speed_jog_prepare_server(0)<0);
    assert(speed_jog_run_server(-1,1000)<0);
    assert(!speed_jog_test_locked());
    SpeedJogStatus sample{};sample.sampled_us=123;
    assert(!speed_jog_read_status(&sample)&&sample.sampled_us==123);
    assert(!speed_jog_read_status(nullptr));
    using Reset=SpeedJogResetResult;
    {
        Rig r;RuntimeRecovery recovery(r);speed_jog_restore_lock(int(Reason::Interlock));
        const auto previous=std::array<std::int32_t,6>{r.previous[0],r.previous[1],r.previous[2],r.previous[3],r.previous[4],r.previous[5]};
        r.run(120);
        assert(speed_jog_test_locked()&&!recovery.commits&&!r.writes);
        assert(speed_jog_read_status(&sample)&&!sample.initialized&&!sample.ready&&!sample.session);
        recovery.id=speed_jog_request_reset(r.now,r.now+300000);
        assert(!r.step()&&speed_jog_reset_result(recovery.id)==Reset::Success);
        assert(recovery.commits==1&&recovery.sample==r.now&&recovery.permits>=122);
        assert(speed_jog_read_status(&sample)&&sample.initialized&&sample.ready&&!sample.locked&&!sample.session);
        assert(sample.state==int(State::Sync)&&sample.reason==0&&!r.writes);
        r.run(150);assert(recovery.commits==1&&!speed_jog_test_busy()&&!r.writes);
        assert(std::equal(previous.begin(),previous.end(),r.previous));
    }
    for(int failure=0;failure<12;++failure){
        Rig r;RuntimeRecovery recovery(r);speed_jog_restore_lock(int(Reason::Interlock));
        if(failure==11)r.delivery_lag=5000;
        r.run(failure==0?50:120);
        r.delivery_lag=0;
        if(failure==1)r.communication=false;
        if(failure==2)r.states[2]=0x40;
        if(failure==3)r.displays[2]=7;
        if(failure==4)r.previous[0]+=10;
        recovery.id=speed_jog_request_reset(r.now,r.now+(failure==10?2000:300000));
        if(failure==5)r.delivery_lag=5000;
        if(failure==6){reset_to_cancel=recovery.id;speed_jog_test_before_reset_commit(cancel_before_reset_commit);}
        if(failure==7)speed_jog_test_before_reset_commit(lock_before_reset_commit);
        if(failure==8){recovery_to_revoke=&recovery;speed_jog_test_before_reset_commit(revoke_recovery_before_commit);}
        if(failure==9||failure==10){delayed_reset_time=r.now+5000;speed_jog_test_before_reset_commit(delay_before_reset_commit);}
        assert(!r.step(false,false));
        const Reset expected[]={Reset::Unstable,Reset::NotReady,Reset::NotReady,Reset::NotReady,
            Reset::Following,Reset::StaleFeedback,Reset::Cancelled,Reset::Cancelled,Reset::NotReady,
            Reset::StaleFeedback,Reset::Expired,Reset::Unstable};
        assert(speed_jog_reset_result(recovery.id)==expected[failure]);
        assert(!recovery.commits&&!r.initialized&&speed_jog_test_locked()&&!r.writes);
        r.communication=true;r.states[2]=0x27;r.displays[2]=8;r.delivery_lag=0;
        std::copy_n(r.actual,6,r.previous);recovery.allowed=true;r.run(150);
        assert(!recovery.commits&&speed_jog_test_locked()&&!r.writes&&!speed_jog_test_busy());
        assert(speed_jog_reset_result(recovery.id)==expected[failure]);
    }
    {
        Rig r;r.warm();speed_jog_stop_request();assert(!r.step(false,false));
        RuntimeRecovery recovery(r);
        for(int i=0;i<120;++i)assert(!r.step(false,false)); // Keep the retired worker object unreaped.
        assert(speed_jog_test_busy());
        recovery.id=speed_jog_request_reset(r.now,r.now+300000);
        assert(!r.step(false,false)&&speed_jog_reset_result(recovery.id)==Reset::SessionActive);
        assert(!recovery.commits&&!r.initialized&&speed_jog_test_locked()&&!r.writes);
        r.io();assert(!speed_jog_test_busy());r.run(120);
        assert(!recovery.commits&&speed_jog_test_locked());
    }
    {
        Rig r;r.reject_sync();r.run(110);
        assert(speed_jog_read_status(&sample)&&!sample.locked&&!sample.session);
        assert(sample.state==int(State::Fault)&&sample.reason==int(Reason::Unsynced));
        const auto rejected=sample;
        const std::array<std::int32_t,6> before={r.previous[0],r.previous[1],r.previous[2],r.previous[3],r.previous[4],r.previous[5]};
        const auto id=speed_jog_request_reset(r.now,r.now+300000);
        assert(!r.step()&&speed_jog_reset_result(id)==Reset::Success);
        assert(speed_jog_read_status(&sample)&&!sample.locked&&!sample.session);
        assert(sample.state==int(State::Sync)&&sample.reason==0);
        assert(sample.fault_us==rejected.fault_us&&sample.fault_reason==rejected.fault_reason);
        assert(std::equal(sample.fault_actual,sample.fault_actual+6,rejected.fault_actual));
        assert(std::equal(sample.fault_target,sample.fault_target+6,rejected.fault_target));
        r.run(130);assert(!r.writes&&!speed_jog_test_busy());
        assert(std::equal(before.begin(),before.end(),r.previous));
        const auto again=speed_jog_request_reset(r.now,r.now+300000);
        assert(!r.step()&&speed_jog_reset_result(again)==Reset::NotLocked);
        // The operator can explicitly obtain a fresh session after recovery;
        // reset itself never enters it or revives an earlier token.
        r.warm();assert(!r.writes&&r.wire.press==0);
    }
    {
        Rig r;r.warm();r.run(130);
        assert(speed_jog_idle_before_gap(r.now+1000));
        r.start();r.run(10);
        assert(!speed_jog_idle_before_gap(r.now+1000));
        r.release();r.step();
        assert(!speed_jog_idle_before_gap(r.now+1000));
        r.run(300);
        assert(speed_jog_idle_before_gap(r.now+1000));
        assert(!speed_jog_idle_before_gap(r.now+3001));
        const auto before=r.writes;
        r.start();r.keep=false; // queued start must never survive the gap
        speed_jog_drop_idle_session();
        r.communication=r.initialized=false;
        assert(!r.step()&&!speed_jog_test_locked()&&!speed_jog_test_busy());
        r.communication=true;
        assert(speed_jog_idle_unchanged(r.actual,r.previous));
        r.actual[0]+=1000;assert(!speed_jog_idle_unchanged(r.actual,r.previous));r.actual[0]-=1000;
        r.previous[1]+=1000;assert(!speed_jog_idle_unchanged(r.actual,r.previous));r.previous[1]-=1000;
        assert(r.connect());r.run(100);
        assert(!speed_jog_test_busy()&&!speed_jog_test_locked());
        r.initialized=true;r.run(130);
        assert(r.writes==before&&speed_jog_read_status(&sample)&&sample.ready&&!sample.session);
        r.warm();assert(!r.wire.press&&r.writes==before);
        speed_jog_stop_request();assert(!speed_jog_idle_before_gap(r.now+1000));
    }
    for(int failure=0;failure<9;++failure){
        Rig r;r.reject_sync();
        if(failure==3){r.actual[0]=200000000;r.previous[0]=r.actual[0];}
        r.run(failure==1?50:110);
        if(failure==0)r.communication=false;
        if(failure==2)r.previous[0]+=10;
        if(failure==4)r.now+=4000;
        if(failure==5)r.initialized=false;
        if(failure==6)r.states[0]=0x40;
        if(failure==7)r.modes[0]=0;
        if(failure==8)r.displays[0]=0;
        const auto id=speed_jog_request_reset(r.now,r.now+300000);
        assert(!r.step(false,false));
        const Reset expected[]={Reset::NotReady,Reset::Unstable,Reset::Following,Reset::Geometry,
            Reset::StaleFeedback,Reset::NotReady,Reset::NotReady,Reset::NotReady,Reset::NotReady};
        assert(speed_jog_reset_result(id)==expected[failure]);
        assert(speed_jog_read_status(&sample)&&!sample.locked&&!sample.session);
        assert(sample.state==int(State::Fault)&&sample.reason==int(Reason::Unsynced));
        assert(!r.writes&&!speed_jog_test_busy());
    }
    for(int scenario=0;scenario<5;++scenario){
        Rig r;r.reject_sync();r.run(110);
        const auto id=speed_jog_request_reset(r.now,r.now+(scenario==3?2000:300000));
        if(scenario==0)assert(speed_jog_cancel_reset(id));
        if(scenario==1){reset_to_cancel=id;speed_jog_test_before_reset_commit(cancel_before_reset_commit);}
        if(scenario==2){
            delayed_reset_time=r.now+5000;
            speed_jog_test_before_reset_commit(delay_before_reset_commit);
        }
        if(scenario==3)r.now+=5000;
        if(scenario==4)speed_jog_test_before_reset_commit(lock_before_reset_commit);
        assert(!r.step());
        const Reset expected[]={Reset::Cancelled,Reset::Cancelled,Reset::StaleFeedback,Reset::Expired,Reset::Cancelled};
        assert(speed_jog_reset_result(id)==expected[scenario]);
        r.run(110);
        assert(speed_jog_read_status(&sample)&&sample.locked==(scenario==4)&&!sample.session);
        assert(sample.state==int(State::Fault)&&sample.reason==int(Reason::Unsynced));
        assert(!r.writes&&!speed_jog_test_busy());
        assert(speed_jog_reset_result(id)==expected[scenario]);
    }
    {
        Rig r;assert(r.connect());r.previous[0]+=1000;
        assert(!r.step(false,false)); // RT retired; worker still owns the peer.
        std::copy_n(r.actual,6,r.previous);
        const auto id=speed_jog_request_reset(r.now,r.now+300000);
        assert(!r.step(false,false)&&speed_jog_reset_result(id)==Reset::SessionActive);
        assert(!speed_jog_test_locked()&&!r.writes);r.io();
    }
    {
        Rig r;const auto home=r.actual[0];r.actual[0]=r.previous[0]=200000000;
        assert(r.connect());assert(!r.step(false,false));r.io();r.run(110);
        assert(speed_jog_read_status(&sample)&&!sample.locked&&!sample.session);
        assert(sample.state==int(State::Fault)&&sample.reason==int(Reason::Geometry));
        auto id=speed_jog_request_reset(r.now,r.now+300000);
        assert(!r.step()&&speed_jog_reset_result(id)==Reset::Geometry);
        assert(!speed_jog_test_locked()&&!r.writes);
        // Correcting the synthetic pose still needs a new explicit request.
        r.actual[0]=r.previous[0]=home;r.run(110);
        assert(speed_jog_read_status(&sample)&&sample.state==int(State::Fault));
        id=speed_jog_request_reset(r.now,r.now+300000);
        assert(!r.step()&&speed_jog_reset_result(id)==Reset::Success);
        assert(speed_jog_read_status(&sample)&&sample.state==int(State::Sync));
        assert(!sample.locked&&!sample.session&&!r.writes);
    }
    {
        Rig r;speed_jog_restore_lock(int(Reason::Following));r.run(110);
        assert(speed_jog_read_status(&sample)&&sample.locked&&sample.reason==int(Reason::Following));
        const auto invalid=speed_jog_request_reset(0,1000);
        assert(invalid&&speed_jog_reset_result(invalid)==Reset::InvalidRequest);
        const auto id=speed_jog_request_reset(r.now,r.now+300000);
        assert(id&&speed_jog_reset_result(id)==Reset::Pending);
        assert(!speed_jog_request_reset(r.now,r.now+300000));
        assert(speed_jog_reset_result(invalid)==Reset::Unknown);
        const std::array<std::int32_t,6> before={r.previous[0],r.previous[1],r.previous[2],r.previous[3],r.previous[4],r.previous[5]};
        assert(!r.step());assert(speed_jog_reset_result(id)==Reset::Success);
        assert(!speed_jog_cancel_reset(id));
        assert(speed_jog_read_status(&sample)&&!sample.locked&&!sample.session&&sample.reason==0);
        assert(sample.state==int(State::Sync)&&!r.writes);
        r.run(130);assert(!r.writes&&!speed_jog_test_busy());
        assert(std::equal(before.begin(),before.end(),r.previous));
        const auto unlocked=speed_jog_request_reset(r.now,r.now+300000);
        assert(!r.step()&&speed_jog_reset_result(unlocked)==Reset::NotLocked);
        r.warm();assert(r.wire.press==0);r.start();r.run(30);r.release();r.run(100);
        assert(speed_jog_test_state()==int(State::Idle));
    }
    {
        Rig r;r.warm();
        auto id=speed_jog_request_reset(r.now,r.now+300000);
        r.step();assert(speed_jog_reset_result(id)==Reset::SessionActive);
        speed_jog_stop_request();r.step(false);
        assert(speed_jog_test_busy()); // RT retired, worker has not freed yet
        id=speed_jog_request_reset(r.now,r.now+300000);
        r.step(false);assert(speed_jog_reset_result(id)==Reset::SessionActive);
        assert(speed_jog_test_locked());r.io();assert(!speed_jog_test_busy());
    }
    for(int fault=0;fault<5;++fault){
        Rig r;speed_jog_restore_lock(int(Reason::Following));
        if(fault==3){r.actual[0]=200000000;r.previous[0]=r.actual[0];}
        r.run(fault==1?50:110);
        if(fault==0)r.communication=false;
        if(fault==2)r.previous[0]+=10;
        if(fault==4)r.now+=4000;
        const auto id=speed_jog_request_reset(r.now,r.now+300000);
        assert(!r.step(false,false));
        const Reset expected[]={Reset::NotReady,Reset::Unstable,Reset::Following,Reset::Geometry,Reset::StaleFeedback};
        assert(speed_jog_reset_result(id)==expected[fault]);
        assert(speed_jog_test_locked()&&!r.writes&&!speed_jog_test_busy());
    }
    for(int scenario=0;scenario<5;++scenario){
        Rig r;speed_jog_restore_lock(int(Reason::Following));r.run(110);
        const auto id=speed_jog_request_reset(r.now,r.now+(scenario==0||scenario==3?2000:300000));
        if(scenario==0)r.now+=5000;
        if(scenario==1)assert(speed_jog_cancel_reset(id));
        if(scenario==2){reset_to_cancel=id;speed_jog_test_before_reset_commit(cancel_before_reset_commit);}
        if(scenario==3||scenario==4){
            delayed_reset_time=r.now+5000;
            speed_jog_test_before_reset_commit(delay_before_reset_commit);
        }
        assert(!r.step());
        const Reset expected[]={Reset::Expired,Reset::Cancelled,Reset::Cancelled,Reset::Expired,Reset::StaleFeedback};
        assert(speed_jog_reset_result(id)==expected[scenario]);
        r.run(150);assert(speed_jog_test_locked()&&!r.writes&&!speed_jog_test_busy());
        assert(speed_jog_reset_result(id)==expected[scenario]);
    }
    for(bool expired:{false,true}){
        Rig r;speed_jog_restore_lock(int(Reason::Following));r.run(110);
        const auto id=speed_jog_request_reset(r.now,r.now+(expired?2000:300000));
        // sampled_us advances normally, but the caller is descheduled before
        // entering tick. The final real clock must detect this missing gap.
        r.delivery_lag=5000;
        assert(!r.step());
        assert(speed_jog_reset_result(id)==(expired?Reset::Expired:Reset::StaleFeedback));
        r.delivery_lag=0;r.run(150);
        assert(speed_jog_test_locked()&&!r.writes&&!speed_jog_test_busy());
    }
    {
        Rig r;r.initialized=false;r.communication=false;r.run(5);
        assert(!r.writes&&!speed_jog_test_locked());
        assert(speed_jog_read_status(&sample));
        assert(sample.sampled_us==r.now&&!sample.initialized&&!sample.ready&&!sample.session);
        assert(std::equal(sample.actual,sample.actual+6,r.actual));
        r.initialized=r.communication=true;r.warm();
        assert(speed_jog_read_status(&sample)&&sample.session&&sample.ready&&!sample.locked);
        assert(sample.state==int(State::Idle));
        assert(!r.writes); // connected Idle also has no PDO write
        auto held=r.previous[0];r.run(40);assert(!r.writes&&r.previous[0]==held);
    }
    for(int joint=0;joint<6;++joint)for(int delta=-4;delta<=4;++delta){
        if(!delta)continue;
        Rig r;r.previous[joint]+=delta;
        const auto initial_target=r.previous[joint],measured=r.actual[joint];
        assert(r.connect());
        // Real standstill can differ from the already-held PDO by a handful
        // of encoder counts. Do not make the fixture's encoder follow it.
        for(int i=0;i<45;++i)assert(!r.step(true,false));
        assert(r.actual[joint]==measured&&r.previous[joint]==initial_target);
        assert(r.wire.ready&&r.wire.valid&&!r.writes);
        assert(speed_jog_read_status(&sample)&&sample.session&&!sample.locked);
        assert(sample.state==int(State::Idle));
        // Once synchronized, external changes to that held PDO still reject
        // the session, even with no target issued by SpeedJog yet.
        r.previous[joint]+=3;
        assert(!r.step(true,false));
        assert(speed_jog_read_status(&sample)&&!sample.session&&!sample.locked);
        assert(sample.state==int(State::Fault)&&sample.reason==int(Reason::Unsynced));
        assert(!r.writes&&!speed_jog_test_busy());
    }
    for(int joint=0;joint<6;++joint)for(int delta:{-9,9}){
        Rig r;r.previous[joint]+=delta;assert(r.connect());
        assert(!r.step(true,false));
        assert(speed_jog_read_status(&sample)&&!sample.session&&!sample.locked);
        assert(sample.state==int(State::Fault)&&sample.reason==int(Reason::Unsynced));
        assert(!r.writes&&!speed_jog_test_busy());
    }
    for(int delta:{-4,4}){
        Rig r;r.previous[0]+=delta;assert(r.connect());
        for(int i=0;i<45;++i)assert(!r.step(true,false));
        assert(r.wire.ready&&r.wire.valid);
        r.start();assert(r.step(true,false));r.run(80);
        assert(speed_jog_test_state()==int(State::Moving)&&!speed_jog_test_locked());
        r.release();r.run(200);
        assert(speed_jog_test_state()==int(State::Idle)&&!speed_jog_test_locked());
    }
    for(int early=0;early<6;++early){
        Rig r;assert(r.connect());
        if(early==0)r.initialized=false;
        if(early==1)r.communication=false;
        if(early==2)r.states[0]=0;
        if(early==3)r.displays[0]=0;
        if(early==4)r.modes[0]=0;
        if(early==5)r.previous[0]+=1000; // not yet synchronized at startup
        assert(!r.step());
        assert(!speed_jog_test_busy()&&!speed_jog_test_locked()&&!r.writes);
        r.initialized=r.communication=true;
        r.states[0]=0x27;r.modes[0]=r.displays[0]=8;
        std::copy_n(r.actual,6,r.previous);
        r.run(30);assert(!r.writes); // readiness does not revive the rejected link
        r.warm();r.start();r.run(30);r.release();r.run(100);
        assert(speed_jog_test_state()==int(State::Idle)&&!speed_jog_test_locked());
    }
    {
        Rig r;r.warm();r.communication=false;
        assert(!r.step()&&!speed_jog_test_locked()); // Idle has never submitted
        r.communication=true;r.warm();r.start();r.run(30);r.release();r.run(100);
        assert(speed_jog_test_state()==int(State::Idle));
        r.communication=false;
        assert(!r.step()&&speed_jog_test_locked()); // Idle after motion stays guarded
    }
    {
        Rig r;r.warm();
        r.token=1;r.sequence=1;r.send(Action::Start);r.send(Action::Stop);r.io();
        r.step();
        assert(speed_jog_test_state()==int(State::Idle)&&!r.writes&&r.wire.press==1);
        r.start();r.run(180);r.release();
        const int before=r.previous[0];r.step();
        assert(speed_jog_test_state()==int(State::Braking));
        // Encoder direction for J1 is negative; continued travel is braking,
        // not an instantaneous freeze or a return to an earlier target.
        assert(r.previous[0]<before);
        r.run(250);assert(speed_jog_test_state()==int(State::Idle));
        const int writes=r.writes;r.run(30);assert(r.writes==writes&&r.wire.ready);
        r.start();r.run(30);r.release();r.run(100);
        assert(speed_jog_test_state()==int(State::Idle)&&!speed_jog_test_locked());
    }
    for(bool lost:{false,true}){
        Rig r;r.warm();r.start();r.run(160);
        interleaved=&r;cut_link=lost;
        speed_jog_test_before_commit(withdraw_before_commit);
        r.step();
        assert(speed_jog_test_state()==int(State::Braking));
        assert(speed_jog_test_reason()==int(lost?Reason::Link:Reason::Released));
        assert(!r.connect()); // includes braking and worker retirement handshake
        r.run(240);
        assert(!speed_jog_test_locked());
        if(lost){
            assert(!speed_jog_test_busy());
            assert(r.connect());r.run(25);assert(r.wire.ready);
            const int writes=r.writes;r.run(30);assert(r.writes==writes);
            r.start();r.run(20);r.release();r.run(80);
        }else assert(speed_jog_test_state()==int(State::Idle));
    }
    for(auto frame:{jog::Frame::Base,jog::Frame::Tool}){
        Rig r;r.frame=int(frame);r.axis=0;r.warm();
        std::array<std::int32_t,6> before{};std::copy_n(r.previous,6,before.begin());
        r.start();r.run(80);
        assert(speed_jog_test_state()==int(State::Moving));
        assert(!std::equal(before.begin(),before.end(),r.previous));
        r.release();r.run(450);
        assert(speed_jog_test_state()==int(State::Idle)&&!speed_jog_test_locked());
    }
    for(bool fold:{false,true}){
        Rig r;jog::Q q=Eigen::Map<const jog::Q>(spec::home);
        if(fold){
            // The encoder-rounded elbow fold used by the offline IK fixture.
            q<<2.0154784137177462,-.32839450036098872,-3.8207565715374025e-7,
               1.3590002471618545,1.1627862182230506,-1.4845838565344194;
            r.frame=int(jog::Frame::Base);r.axis=2;
        }else q(0)=spec::limits[0]-.004; // 1 mrad inside the existing .003 rad guard
        assert(jog::as_counts(q,r.actual));std::copy_n(r.actual,6,r.previous);
        r.warm();r.start();
        const auto expected=fold?Reason::Singular:Reason::Limit;
        for(int i=0;i<6000;++i){
            r.step();
            if(speed_jog_test_state()==int(State::Idle)&&speed_jog_test_reason()==int(expected))break;
        }
        assert(speed_jog_read_status(&sample)&&sample.session&&!sample.locked);
        assert(sample.state==int(State::Idle)&&sample.reason==int(expected));
        assert(speed_jog_test_busy()&&r.wire.ready);
        const int writes=r.writes;const auto old_token=r.token;
        // Delayed/continued keeps on the stopped token cannot restart it.
        r.run(140);assert(r.writes==writes&&r.wire.press==old_token);
        // Change direction with a new deliberate Start on the SAME socket.
        r.keep=false;r.frame=int(jog::Frame::Joint);r.axis=0;r.sign=-1;
        r.start();assert(r.token>old_token);r.run(80);
        assert(speed_jog_test_state()==int(State::Moving)&&r.writes>writes);
        r.release();r.run(200);
        assert(speed_jog_read_status(&sample)&&sample.session&&!sample.locked);
        assert(sample.state==int(State::Idle));
    }
    for(bool early_start:{false,true}){
        Rig r;jog::Q q=Eigen::Map<const jog::Q>(spec::home);q(0)=spec::limits[0]-.004;
        assert(jog::as_counts(q,r.actual));std::copy_n(r.actual,6,r.previous);
        r.warm();r.start();
        for(int i=0;i<500&&speed_jog_test_reason()!=int(Reason::Limit);++i)r.step();
        assert(speed_jog_test_reason()==int(Reason::Limit));
        assert(speed_jog_test_state()==int(State::Braking)||speed_jog_test_state()==int(State::Settling));
        r.keep=false;
        if(early_start){
            // A new token during the brake has no fresh Idle-ready echo and
            // must not borrow the stopped token's Continue-only exception.
            ++r.token;r.sequence=1;r.sign=-1;r.send(Action::Start);
        }else assert(shutdown(r.peer,SHUT_WR)==0);
        r.io();r.run(400);
        assert(!speed_jog_test_busy()&&!speed_jog_test_locked());
        assert(speed_jog_test_state()==int(State::Fault)&&speed_jog_test_reason()==int(Reason::Link));
        const auto writes=r.writes;r.run(100);assert(r.writes==writes);
    }
    {
        Rig r;r.axis=5;r.warm();r.start();r.run(1000);r.keep=false;
        bool braking=false;
        int braking_cycles=0;
        for(int i=0;i<1200;++i){
            r.step();
            if(speed_jog_test_state()==int(State::Braking)){
                braking=true;++braking_cycles;
                assert(speed_jog_test_reason()==int(Reason::Timeout));
                if(braking_cycles==1)assert(!r.connect());
            }
        }
        // Last ramp tick enters Settling, so it is not counted as Braking.
        assert(braking&&braking_cycles==int(std::ceil(10*jog::joint_rate/(jog::jog_decel*jog::dt)))-1);
        assert(!speed_jog_test_busy()&&!speed_jog_test_locked());
        assert(r.connect());r.run(25);assert(r.wire.ready);
        const int writes=r.writes;r.run(30);assert(r.writes==writes);
    }
    for(int failure=0;failure<7;++failure){
        Rig r;r.warm();r.start();r.run(80);r.keep=false;
        const auto held=r.previous[0];
        if(failure==0)r.states[0]=0;
        if(failure==1)r.communication=false;
        if(failure==2)r.displays[0]=0;
        if(failure==3)r.actual[0]+=1000;
        if(failure==4)r.previous[0]+=1000;
        if(failure==5)speed_jog_stop_request();
        if(failure==6)r.actual[0]=200000000; // actual geometry failure after motion
        assert(!r.step());assert(speed_jog_test_locked());
        assert(speed_jog_read_status(&sample)&&sample.locked&&!sample.session);
        assert(sample.state==int(State::Fault));
        if(failure==6)assert(sample.reason==int(Reason::Geometry));
        r.states[0]=0x27;r.communication=true;r.displays[0]=8;
        std::copy_n(r.previous,6,r.actual);
        r.run(30);assert(!r.connect());
        assert(r.previous[0]==held+(failure==4?1000:0)); // never replay held history
    }
    {
        Rig r;r.warm();r.start();r.run(50);r.keep=false;
        r.now+=4000;assert(!r.step());assert(speed_jog_test_locked());
    }
    for(int i=0;i<40;++i){
        Rig r;r.warm();assert(shutdown(r.peer,SHUT_WR)==0);r.io();
        assert(speed_jog_test_busy()); // EOF alone cannot destroy RT's object
        assert(!r.connect());
        r.step(false);assert(speed_jog_test_busy());
        r.io();assert(!speed_jog_test_busy());
        assert(r.connect());r.run(25);assert(!r.writes&&r.wire.ready);
    }
    {
        // Real concurrent publication/retirement stress. Only the worker opens,
        // pumps, and destroys sessions; the other thread alone owns RT state.
        Rig r;
        std::atomic<bool> done{false};
        std::thread network([&]{
            for(int i=0;i<80;++i){
                int pair[2];assert(socketpair(AF_UNIX,SOCK_SEQPACKET,0,pair)==0);
                assert(speed_jog_test_attach(pair[0]));
                for(int n=0;n<25;++n){
                    speed_jog_test_io();
                    Wire w{};
                    while(recv(pair[1],&w,sizeof w,MSG_DONTWAIT)>0){}
                    std::this_thread::yield();
                }
                assert(shutdown(pair[1],SHUT_WR)==0);
                do{speed_jog_test_io();std::this_thread::yield();}
                while(speed_jog_test_busy());
                close(pair[1]);
            }
            done.store(true,std::memory_order_release);
        });
        while(!done.load(std::memory_order_acquire)){
            assert(!r.step(false));
            std::this_thread::yield();
        }
        network.join();
        assert(!speed_jog_test_busy()&&!speed_jog_test_locked());
    }
    {
        // Concurrent readers cannot observe members from two different ticks.
        // No owner connection is opened and every target buffer stays untouched.
        Rig r;r.communication=false;
        std::atomic<bool> done{false};
        std::thread reader([&]{
            while(!done.load(std::memory_order_acquire)){
                SpeedJogStatus s;
                if(!speed_jog_read_status(&s))continue;
                assert(!s.session&&!s.ready&&!s.communication_ready);
                for(int j=0;j<6;++j){
                    assert(s.actual[j]==std::int32_t(s.sampled_us)+j);
                    assert(s.drive_states[j]==std::uint16_t(s.sampled_us+j));
                    assert(s.modes[j]==std::int8_t((s.sampled_us+j)%100));
                    assert(s.displays[j]==std::int8_t((s.sampled_us+j+1)%100));
                }
            }
        });
        for(int i=0;i<5000;++i){
            const auto t=r.now+1000;
            for(int j=0;j<6;++j){
                r.actual[j]=std::int32_t(t)+j;r.states[j]=std::uint16_t(t+j);
                r.modes[j]=std::int8_t((t+j)%100);r.displays[j]=std::int8_t((t+j+1)%100);
            }
            assert(!r.step(false,false));
        }
        done.store(true,std::memory_order_release);reader.join();
        assert(!r.writes&&!speed_jog_test_busy());
    }
    std::puts("PASS SpeedJog: recoverable startup rejection/reset, reset guards/cancellation, geometry fault classification, same-session direction stops, read-only atomic status, no-write default/idle, release priority, same-cycle cancellation, controlled EOF/timeout braking, retirement, reconnect, latched faults, no target replay");
}
