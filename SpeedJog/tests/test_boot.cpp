// Production setup/cycle against an in-memory drive and master simulation.
// Deliberately linked WITHOUT libethercat.a. No device, listener or real clock.
#include "startup_fixture.hpp"
#include <vector>
#define main unused_application_main
#include "../controller/main.cpp"
#undef main

namespace fake {
ec_master site;
struct End {};
struct Command { uint16_t word; uint64_t time; };
uint8_t data[121]{};
ec_domain_t *domain=reinterpret_cast<ec_domain_t*>(data);
unsigned reserved=0,activated=0,sends=0;
uint64_t now=0,all_enabled_since=0,finished_at=0,success_at=0;
std::array<uint16_t,6> drive{},applied{};
std::array<bool,6> retained{};
std::array<unsigned,6> reset_edges{},enable_edges{};
std::array<std::vector<Command>,6> commands;
bool wrong_offsets=false,partial=false,send_failure=false,owner=false,changed=false;
bool fault_stuck=false,fault_late=false,failed_once=false,late_injected=false;
bool runtime_drop=false,retained_drop=false,dropped=false;
bool quickstop=false,stale_feedback=false,stale_now=false;
unsigned clock_reads=0,stale_frames=0;
int gap_case=0;
uint64_t gap_at=0;
unsigned held_ticks=0;
unsigned rx_waits=0,extra_rx=0;
bool awaiting_rx=false;
bool expect_failure=false;

void check_edges(unsigned j,uint16_t word){
    auto &history=commands[j];
    if(retained[j]){
        // Includes the very first frame after master activation.
        if(dropped&&j==0&&!stale_now){assert(word==(quickstop?2:0)&&!NeedPowerOn&&!PowerStatus);}
        else assert(word==15);
        if(history.empty()||history.back().word!=word)history.push_back({word,now});
        return;
    }
    if(history.empty()){
        assert(word==0);
        history.push_back({word,now});
        return;
    }
    const auto before=history.back();
    if(before.word==word)return;
    if(word==0||word==2){
        // A failed start can cancel outstanding transitions, never restart.
        assert(!NeedPowerOn&&!PowerStatus);
    }else{
        assert(NeedPowerOn&&!PowerStatus);
        assert(now-before.time>=2001000);
        const auto expected=before.word==0?0x80:before.word==0x80?6:
                            before.word==6?7:before.word==7?15:-1;
        assert(word==expected);
        if(word==0x80)assert(++reset_edges[j]==1);
        if(word==15)assert(++enable_edges[j]==1);
    }
    history.push_back({word,now});
}

void accept(unsigned j,uint16_t word){
    const auto state=drive[j]&0x6f;
    if(word==2){
        assert(state==7); // Hold an existing quick-stop request, never restart.
    }else if(word==0){
        if(state!=8)drive[j]=0x40;
    }else if(word==0x80){
        // A reset requires its rising edge; holding bit 7 never retries it.
        if(applied[j]!=0x80&&!fault_stuck)drive[j]=0x40;
    }else if(word==6){
        if(state==0x40||state==0x21)drive[j]=0x21;
    }else if(word==7){
        if(state==0x21||state==0x23)drive[j]=0x23;
    }else if(word==15){
        if(state==0x23||state==0x27)
            drive[j]=partial&&j==5?0x23:0x237;
    }else assert(false);
    applied[j]=word;
}
}

extern "C" {
int __wrap_mlockall(int){return 0;}
int __wrap_sched_setscheduler(pid_t,int,const struct sched_param*){return 0;}
int __wrap_clock_nanosleep(clockid_t,int,const timespec *deadline,timespec *){
    if(fake::awaiting_rx){
        assert(TIMESPEC2NS(*deadline)/1000==fake::now+60);
        fake::awaiting_rx=false;++fake::rx_waits;
        return 0;
    }
    // Start the simulated monotonic clock at the scheduled first wakeup.
    // Master activation precedes that wakeup by a variable setup time.
    if(!fake::sends)fake::now=TIMESPEC2NS(*deadline)/1000+5;
    else fake::now+=fake::stale_now?5000:1000;
#ifdef SPEED_JOG_TESTING
    speed_jog_test_set_monotonic_us(fake::now);
#endif
    fake::clock_reads=0;fake::stale_now=false;return 0;
}
uint64_t __wrap_axis_clock_us(){
    ++fake::clock_reads;
    if(fake::rx_waits&&fake::now==fake::gap_at)return fake::now+(fake::gap_case==7?220:60);
    return fake::now+(fake::stale_now&&fake::clock_reads>1?4000:0);
}
ec_master_t *ecrt_open_master(unsigned int n){assert(!n);return &fake::site;}
void ecrt_release_master(ec_master_t*){}
int ecrt_master_reserve(ec_master_t*){
    ++fake::reserved;
    if(fake::changed)fake::site.io[0]^=1;
    return fake::owner?-1:0;
}
ec_domain_t *ecrt_master_create_domain(ec_master_t*){return fake::domain;}
ec_slave_config_t *ecrt_master_slave_config(ec_master_t*,uint16_t,uint16_t p,uint32_t,uint32_t){
    assert(p<8);return reinterpret_cast<ec_slave_config_t*>(fake::data+p);
}
int ecrt_slave_config_pdos(ec_slave_config_t*,unsigned,const ec_sync_info_t*){return 0;}
int ecrt_slave_config_dc(ec_slave_config_t*,uint16_t,uint32_t,int32_t,uint32_t,int32_t){return 0;}
int ecrt_domain_reg_pdo_entry_list(ec_domain_t*,const ec_pdo_entry_reg_t *regs){
    unsigned pos=0;
    for(const auto *r=regs;r->index;++r){
        const auto p=r->position;
        *r->offset=pos;
        if(p>=1&&p<=6)
            pos+=r->index==0x6064||r->index==0x607a?4:r->index==0x6040||r->index==0x6041?2:1;
        else if(p==7)pos+=r->index==0x2022&&(r->subindex==5||r->subindex==7)?4:1;
        else {assert(!p);pos+=r->index==0x6411||r->index==0x6401?2:1;}
    }
    assert(pos==121);
    if(fake::wrong_offsets)++*regs[0].offset;
    return 0;
}
int ecrt_master_activate(ec_master_t*){
    using namespace fake;
    assert(reserved);
    ++activated;
    now=std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count()+5;
    // Invalid bytes ensure the production first-frame initializer fills outputs.
    std::memset(fake::data,0xbd,sizeof fake::data);
    return 0;
}
uint8_t *ecrt_domain_data(const ec_domain_t*){return fake::data;}
size_t ecrt_domain_size(const ec_domain_t*){return 121;}
int ecrt_master_application_time(ec_master_t*,uint64_t){return 0;}
int ecrt_master_receive(ec_master_t*){
    using namespace fake;
    if(rx_waits&&now==gap_at){assert(++extra_rx==1);if(gap_case==8)return -1;}
    // Feed only states reached by a previously successful send, never infer
    // success merely from a control word currently in the output buffer.
    if(fault_late&&!late_injected&&applied[0]==6){
        drive[0]=8;late_injected=true;
    }
    if((runtime_drop||retained_drop)&&!dropped&&success_at&&now-success_at>=40000){
        drive[0]=quickstop?7:0x40;dropped=true;
        stale_now=stale_feedback;
    }
    bool all=true;
    for(unsigned j=0;j<6;++j){
        auto *d=fake::data+14*j;
        std::memcpy(d+7,&drive[j],2);
        std::memcpy(d+9,&site.q[j],4);
        d[13]=8;
        all=all&&enabled(drive[j]);
    }
    if(all){if(!all_enabled_since)all_enabled_since=now;}
    else all_enabled_since=0;
    return 0;
}
int ecrt_domain_process(ec_domain_t*){return 0;}
int ecrt_domain_state(const ec_domain_t*,ec_domain_state_t *s){
    using namespace fake;
    if(gap_case&&success_at&&now-success_at>=150000){
        if(!gap_at)gap_at=now;
        if(now==gap_at||(gap_case==2&&now-gap_at==1000)||(gap_case==4&&now-gap_at==300000)){
            if(gap_case==3)return -1;
            if(gap_case>=5&&!extra_rx){
                awaiting_rx=true;s->working_counter=0;s->wc_state=EC_WC_ZERO;return 0;
            }
            if(gap_case>=5&&gap_case!=6){s->working_counter=24;s->wc_state=EC_WC_COMPLETE;return 0;}
            if(gap_case==6){s->working_counter=0;s->wc_state=EC_WC_ZERO;return 0;}
            s->working_counter=21;s->wc_state=EC_WC_INCOMPLETE;return 0;
        }
    }
    s->working_counter=24;s->wc_state=EC_WC_COMPLETE;return 0;
}
int ecrt_master_state(const ec_master_t*,ec_master_state_t *s){
    s->link_up=1;s->al_states=8;s->slaves_responding=8;return 0;
}
int ecrt_slave_config_state(const ec_slave_config_t*,ec_slave_config_state_t *s){
    s->online=1;s->operational=1;s->al_state=8;return 0;
}
int ecrt_master_sync_reference_clock(ec_master_t*){return 0;}
int ecrt_master_sync_slave_clocks(ec_master_t*){return 0;}
int ecrt_domain_queue(ec_domain_t*){return 0;}
int ecrt_master_send(ec_master_t*){
    using namespace fake;
    ++sends;
    assert(sends<32000); // Every simulated startup must finish or lock.
    assert(!std::memcmp(fake::data+84,site.io.data(),8));
    assert(!std::memcmp(fake::data+101,site.io.data()+8,10));
    std::array<uint16_t,6> words{};
    for(unsigned j=0;j<6;++j){
        auto *d=fake::data+14*j;
        int32_t target;
        std::memcpy(&words[j],d,2);std::memcpy(&target,d+2,4);
        assert(d[6]==8&&target==site.q[j]);
        check_edges(j,words[j]);
    }
    SpeedJogStatus s{};
    assert(speed_jog_read_status(&s)&&!s.session);
    if(!all_enabled_since||now-all_enabled_since<20000)
        assert(!s.ready&&!PowerStatus);
    if(PowerStatus&&gap_at&&now-gap_at<101000&&gap_case!=5){
        ++held_ticks;
        assert(!s.initialized&&!s.ready&&!s.locked&&!NeedPowerOn);
        assert(s.communication_ready==(now!=gap_at));
        assert(!speed_jog_gripper_permitted(now));
        for(auto word:words)assert(word==15);
    }else if(PowerStatus){
        assert((!expect_failure||runtime_drop||retained_drop||gap_case)&&!dropped&&s.ready&&!s.locked&&!NeedPowerOn);
        for(unsigned j=0;j<6;++j){
            assert(words[j]==15);
            assert(retained[j]?commands[j].size()==1:
                   reset_edges[j]==1&&enable_edges[j]==1);
        }
        if(!success_at)success_at=now;
        if(!runtime_drop&&!retained_drop&&!finished_at&&(!gap_case||(!expect_failure&&gap_at)))finished_at=now;
    }else if(!NeedPowerOn){
        assert(expect_failure&&s.locked&&!s.ready);
        if(!finished_at)finished_at=now;
        if(partial){
            for(unsigned j=0;j<6;++j)assert(words[j]==(j==5?0:15));
        }
        if(runtime_drop||retained_drop){
            assert(dropped&&success_at);
            for(unsigned j=0;j<6;++j)assert(words[j]==(j==0&&!stale_now?(quickstop?2:0):15));
            if(stale_now)++stale_frames;
        }
    }
    if(finished_at&&now-finished_at>=200000){
        // Continue 200 cycles after success/failure to catch late retriggers.
        if(fault_stuck){
            for(unsigned j=0;j<6;++j)assert(reset_edges[j]==1&&!enable_edges[j]&&words[j]==0);
        }
        if(fault_late){
            assert(late_injected);
            for(unsigned j=0;j<6;++j)assert(reset_edges[j]==1&&!enable_edges[j]&&words[j]==0);
        }
        if(send_failure){
            assert(failed_once);
            for(unsigned j=0;j<6;++j)assert(reset_edges[j]==1&&enable_edges[j]==1&&words[j]==0);
        }
        if(stale_feedback)assert(stale_frames==1);
        if(gap_case){
            assert(gap_at&&held_ticks==(gap_case==2?1u:gap_case==1||gap_case==4||gap_case==6?101u:0u));
            assert(rx_waits==(gap_case>=5?1u:0u)&&extra_rx==(gap_case>=5&&gap_case!=7?1u:0u));
            assert(!expect_failure?(s.ready&&!s.locked):(!s.ready&&s.locked));
            for(unsigned j=0;j<6;++j)assert(reset_edges[j]==1&&enable_edges[j]==1);
        }
        throw End{};
    }
    if(send_failure&&!failed_once&&words[0]==15){
        failed_once=true;
        return -1; // No drive receives this rejected frame.
    }
    for(unsigned j=0;j<6;++j)accept(j,words[j]);
    return 0;
}
}

int main(int argc,char **argv){
    using namespace fake;
    assert(argc==2);
    const std::string name=argv[1];
    g_general_6s=new General_6S();
    test_robot_func();
    NeedPowerOn=true;
    site.states.fill(0x40);
    site.controls.fill(0);
    site.delta=1000000; // Disabled axes must discard even a distant old target.
    if(name=="retained"||name=="retained-drop"){
        site.states.fill(0x237);site.controls.fill(15);site.delta=3;
    }
    if(name=="partial-retained"){
        for(unsigned j=0;j<3;++j){site.states[j]=0x237;site.controls[j]=15;}
        site.delta=3;
    }
    if(name=="fault"||name=="fault-stuck"){
        site.states.fill(8);site.err=0x2058;site.reg=1;
    }
    owner=name=="owner";changed=name=="changed";wrong_offsets=name=="map";
    partial=name=="partial";send_failure=name=="failed-send";
    fault_stuck=name=="fault-stuck";fault_late=name=="fault-late";
    quickstop=name=="runtime-quickstop";stale_feedback=name=="runtime-stale";
    runtime_drop=name=="runtime-drop"||quickstop||stale_feedback;
    retained_drop=name=="retained-drop";
    expect_failure=partial||send_failure||fault_stuck||fault_late||runtime_drop||retained_drop;
    gap_case=name=="idle-wkc"?1:name=="burst-wkc"?2:name=="domain-failure"?3:name=="repeat-wkc"?4:0;
    if(!gap_case)gap_case=name=="late-rx"?5:name=="missing-rx"?6:name=="slow-rx"?7:name=="failed-rx"?8:0;
    if(gap_case>1&&gap_case!=5&&gap_case!=6)expect_failure=true;
    for(unsigned j=0;j<6;++j){
        drive[j]=site.states[j];applied[j]=site.controls[j];retained[j]=enabled(drive[j]);
    }
    try{
        assert(StartEC()<0);
        assert(!activated&&!sends);
        assert((owner||changed||wrong_offsets)&&reserved==1);
    }catch(const End&){
        assert(name=="ok"||name=="retained"||name=="partial-retained"||
               name=="fault"||gap_case||expect_failure);
        assert(activated==1&&reserved==1);
    }
    unsigned resets=0,enables=0;
    for(unsigned j=0;j<6;++j){resets+=reset_edges[j];enables+=enable_edges[j];}
    std::printf("PASS simulated boot %s, frames=%u, reset edges=%u, enable edges=%u\n",
                argv[1],sends,resets,enables);
}

