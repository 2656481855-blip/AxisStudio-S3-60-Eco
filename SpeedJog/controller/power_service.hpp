#pragma once
#include <array>
#include <cstdint>

namespace power {
enum class Phase:int { Idle, Quiet, DisableOperation, Shutdown, DisableVoltage, Confirmed, Failed };
enum class Issue:int { None, Session, Feedback, Moving, Drive, Timeout, Transmission };
struct Step { bool write=false; std::uint16_t word=0; };
// Servo control only. No signal, process exit, IO or target-position writes.
class Sequence {
    Phase phase_=Phase::Idle;
    Issue issue_=Issue::None;
    std::uint64_t began_=0,entered_=0,last_=0,steady_=0;
    std::array<std::int32_t,6> anchor_{};
    bool anchored_=false;
public:
    Phase phase() const{return phase_;}
    Issue issue() const{return issue_;}
    void start(std::uint64_t now){if(phase_==Phase::Idle){phase_=Phase::Quiet;began_=entered_=now;}}
    void fail(Issue why){phase_=Phase::Failed;issue_=why;}
    Step tick(std::uint64_t sample,std::uint64_t now,bool complete,bool session,
              const std::int32_t *actual,const std::int32_t *target,const std::uint16_t *sw){
        if(phase_==Phase::Idle||phase_==Phase::Failed)return {};
        if(!complete||!sample||sample<=last_||now<sample||now-sample>3000||
           (last_&&sample-last_>3000)){fail(Issue::Feedback);return {};}
        last_=sample;
        if(now<began_||now-began_>12000000||now-entered_>3000000){fail(Issue::Timeout);return {};}
        if(session){fail(Issue::Session);return {};}
        bool matched=true,stable=true,all=true;
        for(unsigned j=0;j<6;++j){
            const auto state=sw[j]&0x6f;
            const bool disabled=(sw[j]&0x4f)==0x40;
            const auto distance=std::int64_t(actual[j])-target[j];
            // Existing motion convergence is 0.0001 rad (~8.35 counts).
            // Round the count threshold outward; no target is modified.
            matched=matched&&(disabled||(distance>=-9&&distance<=9));
            if(!anchored_)anchor_[j]=actual[j];
            const auto drift=std::int64_t(actual[j])-anchor_[j];
            stable=stable&&drift>=-4&&drift<=4;
            if(!disabled&&state!=0x21&&state!=0x23&&state!=0x27){fail(Issue::Drive);return {};}
            if(phase_==Phase::DisableOperation)all=all&&state!=0x27;
            if(phase_==Phase::Shutdown)all=all&&(disabled||state==0x21);
            if(phase_==Phase::DisableVoltage||phase_==Phase::Confirmed)all=all&&disabled;
        }
        anchored_=true;
        if(phase_==Phase::Quiet&&!matched){fail(Issue::Moving);return {};}
        if(phase_==Phase::Confirmed){
            if(!all||!stable)fail(!all?Issue::Drive:Issue::Moving);
            return {};
        }
        if(!stable){
            for(unsigned j=0;j<6;++j)anchor_[j]=actual[j];
            steady_=0;return {};
        }
        if(!all){steady_=0;return {};}
        if(!steady_)steady_=sample;
        const auto dwell=phase_==Phase::Quiet?300000u:100000u;
        if(sample-steady_<dwell)return {};
        entered_=sample;steady_=0;
        switch(phase_){
        case Phase::Quiet:phase_=Phase::DisableOperation;return {true,7};
        case Phase::DisableOperation:phase_=Phase::Shutdown;return {true,6};
        case Phase::Shutdown:phase_=Phase::DisableVoltage;return {true,0};
        case Phase::DisableVoltage:phase_=Phase::Confirmed;return {};
        default:return {};
        }
    }
};
}

int speed_power_prepare(std::uint32_t operator_uid);
void speed_power_run(int listener,std::uint32_t operator_uid);
bool speed_power_active();
power::Step speed_power_tick(std::uint64_t sample,std::uint64_t now,bool complete,bool session,
    const std::int32_t *actual,const std::int32_t *target,const std::uint16_t *states);
void speed_power_failed_send();
bool speed_power_exit_ready(std::uint64_t now);
int speed_power_phase();
int speed_power_issue();
bool speed_power_previous_lock();
int speed_power_previous_reason();
void speed_power_status_persisted(bool clean);

