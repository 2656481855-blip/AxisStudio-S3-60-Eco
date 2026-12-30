#pragma once
#include <array>
#include <cstdint>
#include <cstddef>
#include "ecrt.h"

namespace startup {
using Counts = std::array<std::int32_t,6>;
using Outputs = std::array<std::uint8_t,18>;
struct Snapshot {
    Counts actual{};
    Outputs io{};
    std::array<std::uint16_t,6> states{},controls{};
    std::uint64_t sampled_us=0;
    std::uint16_t initial_word(unsigned j) const {
        return (states[j]&0x6f)==0x27?0x000f:0;
    }
};
struct Failure {
    const char *reason=nullptr;
    unsigned slave=0,index=0,sub=0;
    std::int64_t value=0;
    void report() const;
};
constexpr bool aligned(std::int32_t a,std::int32_t b){
    const auto diff=std::int64_t(a)-b;
    return diff>=-4 && diff<=4;
}
constexpr bool disabled(std::uint16_t sw){return (sw&0x4f)==0x40;}
constexpr bool enabled(std::uint16_t sw){return (sw&0x6f)==0x27;}
constexpr bool fault(std::uint16_t sw){return (sw&0x4f)==8;}
constexpr bool startable(std::uint16_t sw){
    return disabled(sw)||fault(sw)||enabled(sw)||(sw&0x6f)==0x21||(sw&0x6f)==0x23;
}

// Synchronous CoE uploads only. Never call from the cyclic thread.
// A failed acquisition cannot publish a partial snapshot.
bool acquire(ec_master_t *master,Snapshot &out,Failure &failure,
             const Snapshot *previous=nullptr,const Outputs *expected=nullptr);
bool same_output_map(const unsigned *positions, std::size_t count);

// Original test.out control words, issued ONCE per explicit process start.
// Status feedback gates every transition. Existing CSP-enabled axes retain F;
// they must never receive the cold-start reset/disable words.
enum class Phase { WaitBus, Settling, Reset, Ready, Switched, Requested, Confirmed, Blocked };
enum class Issue { None, Time, Feedback, Drive, Displacement, Mode, Transmission };
struct FeedbackDiagnostic {
    std::uint64_t observed_us=0,age_us=0,period_us=0;
    std::uint32_t complete_flags=0;
};
struct Step {
    bool write=false;
    std::array<std::uint16_t,6> words{};
    bool track=false;
};
class Sequence {
    Counts start{};
    std::array<bool,6> retained{},fault_pending{};
    std::uint64_t began=0,entered=0,last=0,steady=0;
    Phase phase_=Phase::WaitBus;
    Phase failed_from_=Phase::WaitBus;
    Issue issue_=Issue::None;
    FeedbackDiagnostic feedback_{};
    std::uint64_t last_idle_gap=0,good_since=0;
    bool idle_hold=false;
    bool requested_=false;
    bool all_retained=true;
    Step command(std::uint16_t word,bool track=true) const {
        Step result;result.write=true;result.track=track;
        for(unsigned j=0;j<6;++j)result.words[j]=retained[j]?0x000f:word;
        return result;
    }
    Step block(Issue why){
        if(phase_==Phase::Blocked)return {};
        failed_from_=phase_;phase_=Phase::Blocked;issue_=why;
        idle_hold=false;
        // The cyclic owner cancels only axes with fresh, known non-enabled
        // feedback. An expired sample must not cause a blanket torque drop.
        return {};
    }
public:
    static constexpr std::uint64_t interval_us=2001000,phase_timeout_us=5000000;
    // Bus activation may take tens of seconds before complete OP feedback.
    // Budget it separately from the five bounded drive-response stages.
    static constexpr std::uint64_t bus_timeout_us=60000000,total_timeout_us=90000000;
    explicit Sequence(const Snapshot &initial):start(initial.actual),began(initial.sampled_us){
        for(unsigned j=0;j<6;++j){
            retained[j]=enabled(initial.states[j]);
            fault_pending[j]=fault(initial.states[j]);
            all_retained=all_retained&&retained[j];
        }
    }
    Phase phase() const{return phase_;}
    Issue issue() const{return issue_;}
    bool confirmed() const{return phase_==Phase::Confirmed;}
    bool holding_idle() const{return idle_hold;}
    bool requested() const{return requested_;}
    bool recoverable() const {
        return phase_==Phase::Blocked&&failed_from_==Phase::Confirmed&&issue_==Issue::Feedback;
    }
    bool recovery_sample_valid(std::uint64_t sample) const{return recoverable()&&sample&&sample>last;}
    const FeedbackDiagnostic &feedback_diagnostic() const{return feedback_;}
    // RT only, after an explicit software RESET has passed fresh complete CSP,
    // standstill, target alignment, no-session and no-power-operation checks.
    // This changes no PDO word/target and never replays the startup sequence.
    bool confirm_runtime_recovery(std::uint64_t sample){
        if(!recovery_sample_valid(sample))return false;
        phase_=Phase::Confirmed;issue_=Issue::None;failed_from_=Phase::WaitBus;
        last=sample;return true;
    }
    Step failed_send(){
        // Preserve the first diagnostic, but a subsequent failed send must
        // revoke feedback-only recovery eligibility rather than hide behind it.
        if(recoverable())issue_=Issue::Transmission;
        return block(Issue::Transmission);
    }
    // Keep the one-shot latch after startup. A drive dropping out of enabled
    // cannot trigger another reset/start through a UI reconnect or reset.
    // A feedback-only interruption may later be explicitly reconfirmed by RT;
    // a cold-start, drive, mode or transmission failure remains non-recoverable.
    void observe_running(std::uint64_t sample,std::uint64_t now,bool complete,
                         const std::uint16_t *sw,const std::int8_t *display,
                         std::uint32_t complete_flags=0,bool idle_verified=false){
        if(!confirmed())return;
        const bool timely=sample>last&&now>=sample&&now-sample<=3000&&sample-last<=3000;
        // A WKC shortfall is never valid input. Quarantine only an isolated
        // idle sample. Do not change any drive word or clear any fault latch.
        const bool isolated=!complete&&complete_flags==4&&timely&&idle_verified&&
            !idle_hold&&(!last_idle_gap||sample-last_idle_gap>=1000000);
        if(!timely||(!complete&&!isolated)){
            feedback_={now,now>=sample?now-sample:0,sample>=last?sample-last:0,complete_flags};
            block(Issue::Feedback);return;
        }
        last=sample;
        for(unsigned j=0;j<6;++j){
            if(!enabled(sw[j])){block(Issue::Drive);return;}
            if(display[j]!=8){block(Issue::Mode);return;}
        }
        if(isolated){
            last_idle_gap=sample;good_since=0;idle_hold=true;
        }else if(idle_hold){
            if(!idle_verified){block(Issue::Displacement);return;}
            if(!good_since)good_since=sample;
            if(sample-good_since>=100000)idle_hold=false;
        }
    }
    Step tick(std::uint64_t sample,std::uint64_t now,bool complete,
              const std::int32_t *actual,const std::int32_t *previous,
              const std::uint16_t *sw,const std::int8_t *display){
        if(phase_==Phase::Blocked || confirmed())return {};
        if(!began||!sample||sample<began||now<sample||now-sample>3000||
           sample<=last||now-began>total_timeout_us)return block(Issue::Time);
        if(phase_==Phase::WaitBus){
            if(now-began>bus_timeout_us)return block(Issue::Time);
            if(!complete)return {};
            phase_=Phase::Settling;entered=sample;
        }else if(!complete||sample-last>3000)return block(Issue::Feedback);
        last=sample;
        if(now-entered>phase_timeout_us)return block(Issue::Time);
        bool all=true;
        for(int j=0;j<6;++j){
            if(!aligned(actual[j],start[j])||!aligned(previous[j],actual[j]))
                return block(Issue::Displacement);
            const auto state=sw[j]&0x6f;
            if(retained[j]){
                if(!enabled(sw[j]))return block(Issue::Drive);
                if(display[j]!=8)return block(Issue::Mode);
                continue;
            }
            if(fault(sw[j])){
                if(!fault_pending[j]||(phase_!=Phase::Settling&&phase_!=Phase::Reset))
                    return block(Issue::Drive);
                if(phase_==Phase::Reset)all=false;
                continue;
            }
            if(sw[j]&8)return block(Issue::Drive); // fault reaction, not reset-ready
            fault_pending[j]=false;
            switch(phase_){
            case Phase::Settling:
            case Phase::Reset:
                if(!disabled(sw[j])&&state!=0x21&&state!=0x23)return block(Issue::Drive);
                if(phase_==Phase::Reset)all=all&&disabled(sw[j]);
                break;
            case Phase::Ready:
                if(!disabled(sw[j])&&state!=0x21)return block(Issue::Drive);
                all=all&&state==0x21;
                break;
            case Phase::Switched:
                if(state!=0x21&&state!=0x23)return block(Issue::Drive);
                all=all&&state==0x23&&display[j]==8;
                break;
            case Phase::Requested:
                if(state!=0x23&&!enabled(sw[j]))return block(Issue::Drive);
                if(display[j]!=8)return block(Issue::Mode);
                all=all&&enabled(sw[j]);
                break;
            default:return block(Issue::Drive);
            }
        }
        if(!all){steady=0;return {};}
        if(!steady)steady=sample;
        if(sample-steady<20000)return {};
        if(phase_==Phase::Settling&&all_retained){phase_=Phase::Confirmed;return {};}
        if(phase_!=Phase::Requested&&sample-entered<interval_us)return {};
        entered=sample;steady=0;
        switch(phase_){
        case Phase::Settling:phase_=Phase::Reset;return command(0x0080);
        case Phase::Reset:phase_=Phase::Ready;return command(0x0006);
        case Phase::Ready:phase_=Phase::Switched;return command(0x0007);
        case Phase::Switched:phase_=Phase::Requested;requested_=true;return command(0x000f);
        case Phase::Requested:phase_=Phase::Confirmed;return {};
        default:return block(Issue::Drive);
        }
    }
};
} // namespace startup
