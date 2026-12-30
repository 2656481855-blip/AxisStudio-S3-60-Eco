#include "startup_fixture.hpp"
#include <vector>

void acquisition(){
    ec_master m;
    Failure why;
    Snapshot a,b;
    const auto q=m.q;
    m.delta=4;
    assert(acquire(&m,a,why)&&a.actual==q&&a.io==m.io&&m.reads==76);
    assert(acquire(&m,b,why,&a,&m.io)&&b.actual==q&&b.io==m.io);
    for(unsigned j=0;j<6;++j){
        assert(a.states[j]==0x40&&a.controls[j]==0&&a.initial_word(j)==0);
    }
    auto reject=[&](ec_master copy,const Snapshot *old=nullptr,const Outputs *expected=nullptr){
        Snapshot v=a;
        v.actual[2]=123;v.io[0]=37;v.states[1]=0xaaaa;
        assert(!acquire(&copy,v,why,old,expected)&&why.reason);
        assert(v.actual[2]==123&&v.io[0]==37&&v.states[1]==0xaaaa);
    };
    for(int n=1;n<=76;++n){
        ec_master probe;probe.short_read=n;reject(probe);
        probe.short_read=-1;probe.failed_read=n;reject(probe);
    }
    for(int n=2;n<8;++n){ec_master bad;bad.io[n]=1;reject(bad);}
    const unsigned offsets[]={84,85,86,87,88,101,102,103,105,107,109};
    assert(same_output_map(offsets,11)&&!same_output_map(offsets,10));
    for(int n=0;n<11;++n){
        unsigned shifted[11];std::copy_n(offsets,11,shifted);shifted[n]++;
        assert(!same_output_map(shifted,11));
    }
    for(auto state:{0x40u,0x21u,0x23u,8u}){
        auto probe=m;probe.states.fill(state);probe.delta=1000000;
        if(state==8){probe.err=0x2058;probe.reg=5;}
        assert(acquire(&probe,b,why)&&b.actual==q);
        for(unsigned j=0;j<6;++j)assert(b.initial_word(j)==0);
    }
    auto live=m;live.states.fill(0x237);live.cw=15;
    assert(acquire(&live,b,why)&&b.actual==q);
    for(unsigned j=0;j<6;++j)assert(b.states[j]==0x237&&b.initial_word(j)==15);
    for(unsigned j=0;j<6;++j){
        auto bad=live;bad.controls[j]=7;reject(bad);
        bad=live;bad.modes[j]=1;reject(bad);
        bad=live;bad.displays[j]=1;reject(bad);
        for(auto state:{0x07u,0x0fu,0u,0x11u}){
            bad=m;bad.states[j]=state;reject(bad);
        }
    }
    auto mixed=m;mixed.states[2]=0x237;mixed.controls[2]=15;
    assert(acquire(&mixed,b,why)&&b.initial_word(2)==15&&b.initial_word(0)==0);
    for(bool retained:{false,true}){
        ec_master buffer;
        buffer.q={-92059,-65505,117710,-107754,182242,-274151};
        buffer.states.fill(retained?0x237:0x40);buffer.cw=retained?15:0;
        const jog::Q pose=jog::measured_radians(buffer.q.data());
        assert(!jog::geometry_ok(pose)&&jog::geometry_feedback_ok(pose));
        Snapshot first,second;
        assert(acquire(&buffer,first,why)&&first.actual==buffer.q);
        assert(acquire(&buffer,second,why,&first,&first.io)&&second.actual==buffer.q);
        for(unsigned j=0;j<6;++j)assert(second.initial_word(j)==(retained?15:0));
        // Only the planning margin is relaxed; real envelope overlap still
        // refuses acquisition before any startup output can be requested.
        auto overlap=buffer;jog::Q invalid=pose;invalid(4)-=.2;
        assert(jog::as_counts(invalid,overlap.q.data()));
        assert(!jog::geometry_feedback_ok(jog::measured_radians(overlap.q.data())));
        reject(overlap);assert(std::strcmp(why.reason,"measured pose outside model")==0);
    }
    auto bad=live;bad.delta=5;reject(bad);bad.delta=-5;reject(bad);
    bad=m;bad.err=0x2058;reject(bad);assert(why.value==0x2058);
    bad=m;bad.reg=0x05;reject(bad);bad=m;bad.velocity=1;reject(bad);
    bad=m;bad.q[1]=INT32_MAX;reject(bad);
    bad=m;bad.q[3]+=5;reject(bad,&a);
    bad=m;bad.states[3]=0x21;reject(bad,&a);
    bad=m;bad.controls[3]=6;reject(bad,&a);
    bad=m;bad.io[9]^=1;reject(bad,&a);reject(bad,nullptr,&a.io);
    bad=m;bad.changing_io=true;bad.io_reads=0;reject(bad);
    bad=m;bad.link=false;reject(bad);bad=m;bad.busy=true;reject(bad);
    bad=m;bad.count=7;reject(bad);bad=m;bad.bad_id=true;reject(bad);
    bad=m;bad.bad_state=true;reject(bad);
    a.sampled_us=1;reject(m,&a);
    assert(!aligned(INT32_MIN,INT32_MAX));
    std::puts("PASS live input simulator: 76 short + 76 failed reads, retained CSP, buffer pose accepted, hard overlap refused, one-shot fault entry, measured first target");
}

Snapshot initial_snapshot(uint16_t state,unsigned retained){
    Snapshot s;
    s.actual=ec_master{}.q;s.sampled_us=1000000;
    for(unsigned j=0;j<6;++j){
        s.states[j]=(retained&(1u<<j))?0x237:state;
        s.controls[j]=enabled(s.states[j])?15:0;
    }
    return s;
}
struct Rig{
    struct Event {uint64_t time;std::array<uint16_t,6> words;};
    Snapshot initial;
    Counts q,prior;
    std::array<uint16_t,6> sw,words;
    int8_t display[6]={8,8,8,8,8,8};
    uint64_t time=1000000;
    Sequence seq;
    std::vector<Event> events;
    bool respond=true;
    unsigned stuck_reset=0,stuck_enable=0;
    Rig(uint16_t state=0x40,unsigned retained=0):
        initial(initial_snapshot(state,retained)),q(initial.actual),prior(q),sw(initial.states),seq(initial){
        for(unsigned j=0;j<6;++j)words[j]=initial.initial_word(j);
    }
    void response(){
        for(unsigned j=0;j<6;++j){
            switch(words[j]){
            case 0:if(!enabled(sw[j])&&(sw[j]&0x4f)!=8)sw[j]=0x40;break;
            case 0x80:sw[j]=(stuck_reset&(1u<<j))?8:0x40;break;
            case 6:sw[j]=0x21;break;
            case 7:sw[j]=0x23;break;
            case 15:sw[j]=(stuck_enable&(1u<<j))?0x23:0x237;break;
            default:assert(false);
            }
        }
    }
    void apply(const Step &r){
        if(!r.write)return;
        events.push_back({time,r.words});words=r.words;
        if(r.track)prior=q;
        for(unsigned j=0;j<6;++j)
            if(enabled(initial.states[j]))assert(r.words[j]==15);
    }
    Step next(bool ok=true,uint64_t age=20){
        time+=1000;
        if(respond)response();
        const auto r=seq.tick(time,time+age,ok,q.data(),prior.data(),sw.data(),display);
        apply(r);return r;
    }
    void running(bool ok=true,uint64_t age=20){
        time+=1000;
        seq.observe_running(time,time+age,ok,sw.data(),display);
    }
    unsigned count(unsigned j,uint16_t word) const{
        return unsigned(std::count_if(events.begin(),events.end(),[&](const Event &e){return e.words[j]==word;}));
    }
    void until(Phase p,unsigned max_ticks=25000){
        for(unsigned i=0;i<max_ticks&&seq.phase()!=p&&seq.phase()!=Phase::Blocked;++i)next();
        assert(seq.phase()==p);
    }
    void blocked(){
        assert(seq.phase()==Phase::Blocked&&!seq.confirmed());
        sw.fill(0x40);respond=false;
        const auto n=events.size();
        for(unsigned i=0;i<100;++i)assert(!next().write);
        assert(events.size()==n);
    }
    void expected_sequence(unsigned j) const{
        constexpr uint16_t expected[]={0x80,6,7,15};
        assert(events.size()==4);
        uint64_t last=initial.sampled_us;
        for(unsigned k=0;k<4;++k){
            assert(events[k].words[j]==expected[k]);
            assert(events[k].time-last>=2001000);
            last=events[k].time;
        }
    }
};

void startup_budget(){
    // The recorded controller needed ~22.44 s to bring its bus into complete
    // OP feedback. That wait must not consume the four original 2.001 s dwells.
    for(uint64_t bus_delay:{22000000ull,30000000ull,59900000ull}){
        for(unsigned retained:{0u,0x3fu}){
            Rig r(0x40,retained);
            for(unsigned i=0;i<50;++i)assert(!r.next(false).write);
            r.time=r.initial.sampled_us+bus_delay-1000;
            assert(!r.next(false).write&&r.seq.phase()==Phase::WaitBus);
            const auto connected=r.time+1000;
            r.until(Phase::Confirmed);
            if(retained){assert(r.events.empty()&&r.time-connected>=20000);}
            else{
                for(unsigned j=0;j<6;++j)r.expected_sequence(j);
                assert(r.events.front().time-connected>=Sequence::interval_us);
                assert(r.time-r.initial.sampled_us>30000000);
            }
            assert(r.time-r.initial.sampled_us<90000000);
        }
    }
    {Rig r;r.time+=60000000;r.next(false);
     assert(r.seq.issue()==Issue::Time);r.blocked();assert(r.events.empty());}
    {Rig r;r.time+=60000000;r.next();
     assert(r.seq.issue()==Issue::Time);r.blocked();assert(r.events.empty());}
    // A late bus does not lengthen an individual drive-response timeout.
    {Rig r;r.time+=30000000;r.next(false);r.until(Phase::Ready);
     r.respond=false;r.sw.fill(0x40);const auto entered=r.time;
     r.until(Phase::Blocked);assert(r.seq.issue()==Issue::Time);
     assert(r.time-entered<=Sequence::phase_timeout_us+1000);
     assert(r.count(0,0x80)==1&&r.count(0,6)==1&&r.count(0,7)==0);r.blocked();}
    {Rig r;r.time+=30000000;r.next(false);r.until(Phase::Ready);
     r.next(false);assert(r.seq.issue()==Issue::Feedback);r.blocked();}
    {Rig r;r.time+=30000000;r.next(false);r.until(Phase::Confirmed);
     r.running(false);assert(r.seq.issue()==Issue::Feedback);r.blocked();}
    std::puts("PASS startup budgets: 22/30/59.9 s bus wait, unchanged dwell, bounded wait/phase, no retry after timeout or feedback loss");
}

void sequence(){
    for(auto state:{uint16_t(0x40),uint16_t(0x21),uint16_t(0x23),uint16_t(8)}){
        Rig r(state);
        for(unsigned i=0;i<50;++i)assert(!r.next(false).write);
        r.until(Phase::Confirmed);
        assert(r.seq.requested());
        for(unsigned j=0;j<6;++j)r.expected_sequence(j);
        for(unsigned i=0;i<6000;++i)assert(!r.next().write);
    }
    {Rig r(0x40,0x3f);r.until(Phase::Confirmed);
     assert(r.time-r.initial.sampled_us>=20000&&r.time-r.initial.sampled_us<100000);
     assert(r.events.empty());}
    for(unsigned j=0;j<6;++j){
        {Rig r(8,1u<<j);r.until(Phase::Confirmed);
         r.expected_sequence((j+1)%6);
         for(const auto &e:r.events)assert(e.words[j]==15);}
        {Rig r;r.respond=false;r.sw[j]=8;r.next();r.blocked();assert(r.count(j,0x80)==0);}
        {Rig r(8);r.stuck_reset=1u<<j;r.until(Phase::Blocked);r.blocked();
         assert(r.count(j,0x80)==1&&r.count(j,6)==0&&r.count(j,15)==0);}
        {Rig r(8);r.until(Phase::Reset);r.next();r.respond=false;r.sw[j]=8;
         r.next();r.blocked();assert(r.count(j,0x80)==1&&r.count(j,6)==0);}
        {Rig r;r.until(Phase::Ready);r.respond=false;r.sw[j]=8;
         r.next();r.blocked();assert(r.count(j,0x80)==1&&r.count(j,15)==0);}
        {Rig r;r.until(Phase::Ready);r.q[j]+=5;
         r.next();r.blocked();assert(r.count(j,15)==0);}
        {Rig r;r.until(Phase::Switched);r.display[j]=1;
         r.until(Phase::Blocked);r.blocked();assert(r.count(j,15)==0);}
        {Rig r;r.stuck_enable=1u<<j;r.until(Phase::Blocked);r.blocked();
         assert(r.count(j,0x80)==1&&r.count(j,15)==1);}
        {Rig r(0x40,0x3f);r.respond=false;r.sw[j]=0x40;
         r.next();r.blocked();assert(r.events.empty()||r.events[0].words[j]==15);}
        {Rig r(0x40,0x3f);r.display[j]=1;r.next();r.blocked();}
    }
    {Rig r;r.until(Phase::Ready);r.next(false);r.blocked();}
    {Rig r;r.until(Phase::Ready);r.next(true,3001);r.blocked();}
    {Rig r;r.until(Phase::Ready);r.time+=4000;r.next();r.blocked();}
    {Rig r;r.time+=Sequence::bus_timeout_us;r.next(false);r.blocked();}
    {Rig r;r.until(Phase::Ready);r.apply(r.seq.failed_send());r.blocked();
     assert(r.count(0,0x80)==1&&r.count(0,15)==0);}
    {Rig r;r.until(Phase::Requested);assert(!r.seq.confirmed());
     r.apply(r.seq.failed_send());r.blocked();assert(r.count(0,15)==1);}
    {Rig r(8);r.until(Phase::Reset);r.respond=false;r.sw[0]=0x0f;
     r.next();r.blocked();assert(r.count(0,0x80)==1);}
    {Rig r;r.until(Phase::Requested);r.respond=false;r.sw.fill(0x23);
     for(unsigned i=0;i<50;++i){r.next();assert(!r.seq.confirmed());}
     r.sw.fill(0x237);
     for(unsigned i=0;i<20;++i){r.next();assert(!r.seq.confirmed());}
     r.next();assert(r.seq.confirmed());}
    std::puts("PASS drive startup: original command order and dwell, retained axes never reset, six acknowledgements, no retry/replay");
}

void running_latch(){
    for(auto retained:{0u,0x3fu}){
        for(unsigned j=0;j<6;++j){
            for(auto state:{uint16_t(0x40),uint16_t(0x23),uint16_t(8),uint16_t(7)}){
                Rig r(0x40,retained);r.until(Phase::Confirmed);
                for(unsigned i=0;i<100;++i){r.running();assert(r.seq.confirmed());}
                const auto before=r.events.size();
                r.sw[j]=state;r.running();assert(r.seq.issue()==Issue::Drive);
                r.sw.fill(0x237);r.running();r.blocked();
                assert(r.events.size()==before);
            }
            Rig r(0x40,retained);r.until(Phase::Confirmed);r.display[j]=1;
            r.running();assert(r.seq.issue()==Issue::Mode);r.display[j]=8;r.blocked();
        }
        {Rig r(0x40,retained);r.until(Phase::Confirmed);r.running(false);
         assert(r.seq.issue()==Issue::Feedback);r.blocked();}
        {Rig r(0x40,retained);r.until(Phase::Confirmed);r.running(true,3001);
         assert(r.seq.issue()==Issue::Feedback);r.blocked();}
        {Rig r(0x40,retained);r.until(Phase::Confirmed);r.time+=4000;r.running();
         assert(r.seq.issue()==Issue::Feedback);r.blocked();}
    }
    std::puts("PASS post-start latch: dropout, quick stop, fault, mode, stale/lost feedback never restart enable sequence");
}
void explicit_runtime_recovery(){
    for(auto retained:{0u,0x3fu})for(unsigned failure=0;failure<3;++failure){
        Rig r(0x40,retained);r.until(Phase::Confirmed);
        const auto commands=r.events.size();
        if(failure==2)r.time+=4000;
        r.time+=1000;
        const auto age=failure==1?3001u:20u;
        r.seq.observe_running(r.time,r.time+age,failure!=0,r.sw.data(),r.display,failure==0?4u:0u);
        assert(r.seq.recoverable()&&!r.seq.confirmed());
        const auto captured=r.seq.feedback_diagnostic();
        assert(captured.age_us==age&&captured.period_us==(failure==2?5000u:1000u));
        assert(captured.complete_flags==(failure==0?4u:0u));
        for(unsigned i=0;i<120;++i)r.running();
        assert(r.seq.recoverable()&&!r.seq.confirmed());
        assert(r.seq.feedback_diagnostic().observed_us==captured.observed_us);
        assert(!r.seq.confirm_runtime_recovery(0));
        // The separate RT reset validator supplies these verified samples;
        // Sequence never issues any control word while reconfirming readiness.
        assert(r.seq.recovery_sample_valid(r.time));
        assert(r.seq.confirm_runtime_recovery(r.time));
        assert(r.seq.confirmed()&&!r.seq.recoverable());
        assert(!r.seq.confirm_runtime_recovery(r.time+1));
        for(unsigned i=0;i<100;++i)r.running();
        assert(r.seq.confirmed()&&r.events.size()==commands);
        r.running(false);
        assert(r.seq.recoverable()&&r.seq.feedback_diagnostic().observed_us>captured.observed_us);
        assert(r.events.size()==commands);
    }
    {Rig r;r.until(Phase::Ready);r.next(false);assert(!r.seq.recoverable());
     assert(!r.seq.confirm_runtime_recovery(r.time+100000));r.blocked();}
    {Rig r;r.until(Phase::Confirmed);r.running(false);assert(r.seq.recoverable());
     const auto first=r.seq.feedback_diagnostic().observed_us;
     r.seq.failed_send();assert(r.seq.issue()==Issue::Transmission&&!r.seq.recoverable());
     assert(r.seq.feedback_diagnostic().observed_us==first);
     assert(!r.seq.confirm_runtime_recovery(r.time+100000));r.blocked();}
    for(unsigned failure=0;failure<3;++failure){
        Rig r;r.until(Phase::Confirmed);
        if(failure==0){r.sw[0]=0x40;r.running();}
        else if(failure==1){r.display[0]=0;r.running();}
        else r.seq.failed_send();
        assert(!r.seq.recoverable());
        assert(!r.seq.confirm_runtime_recovery(r.time+100000));r.blocked();
    }
    std::puts("PASS explicit runtime reconfirmation: feedback-only eligibility, immutable first diagnostic, no automatic resume/enable replay, cold/drive/mode/send failures remain blocked");
}
void idle_wkc(){
    for(int test=0;test<10;++test){
        Rig r;r.until(Phase::Confirmed);
        auto frame=[&](unsigned flags,bool idle=true,uint64_t age=5){
            r.time+=1000;
            r.seq.observe_running(r.time,r.time+age,!flags,r.sw.data(),r.display,flags,idle);
        };
        frame(test==0?12:4,test!=1,test==2?3001:5);
        if(test>=3){
            assert(r.seq.holding_idle()&&r.seq.confirmed());
            if(test==3)frame(4);
            if(test==4)frame(0,false);
            if(test==5){r.sw[0]=7;frame(0);}
            if(test==6){r.display[1]=1;frame(0);}
            if(test==7)r.seq.failed_send();
            if(test>=8){
                for(int i=0;i<100;++i){frame(0);assert(r.seq.holding_idle());}
                frame(0);assert(!r.seq.holding_idle()&&r.seq.confirmed());
                if(test==9){
                    for(int i=0;i<900;++i)frame(0);
                    frame(4);assert(r.seq.holding_idle());continue;
                }
                frame(4);
            }
        }
        assert(!r.seq.holding_idle()&&r.seq.phase()==Phase::Blocked);
    }
    std::puts("PASS idle WKC admission, probation, cooldown and escalations");
}
int main(){acquisition();startup_budget();sequence();running_latch();explicit_runtime_recovery();idle_wkc();}
