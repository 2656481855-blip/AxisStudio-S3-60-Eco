#include "speed_jog.hpp"
#include "../../AxisJog/field.h"
#include "../../AxisJog/jog.hpp"
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <new>
#include <poll.h>
#include <time.h>
#include <unistd.h>

namespace {
struct Session {
    Session(int descriptor,axis_field *connection):fd(descriptor),field(connection){}
    int fd;
    axis_field *field;
    std::atomic<bool> disconnected{false},retired{false};
    bool has_written=false; // RT only: this session has submitted a motion target
};
static_assert(std::atomic<Session*>::is_always_lock_free);
static_assert(std::atomic<bool>::is_always_lock_free);
std::atomic<Session*> published{nullptr};
using Reset=SpeedJogResetResult;
constexpr std::uint64_t lock_bit=std::uint64_t(1)<<63;
constexpr std::uint64_t request_mask=(lock_bit-1)>>8;
// The lock bit and reset result share ONE atomic commit. Cancellation and
// successful unlock cannot both win, nor can success precede the actual unlock.
std::atomic<std::uint64_t> control{std::uint64_t(Reset::Unknown)},next_reset{1};
std::atomic<std::uint64_t> reset_issued{0},reset_deadline{0};
// Hold the success receipt until the RT-only readiness callback has completed.
// The existing control CAS remains the sole cancellation/unlock linearization.
std::atomic<std::uint64_t> recovery_finishing{0};
std::atomic_flag reset_producer=ATOMIC_FLAG_INIT;
std::atomic<bool> worker_present{false};
bool motion_locked(){return (control.load(std::memory_order_acquire)&lock_bit)!=0;}
std::uint64_t reset_id(std::uint64_t word){return (word>>8)&request_mask;}
Reset reset_code(std::uint64_t word){return Reset(word&255);}
bool reset_pending(std::uint64_t word){return reset_id(word)&&reset_code(word)==Reset::Pending;}
void lock_motion(){
    auto before=control.load(std::memory_order_acquire);
    for(;;){
        auto after=before|lock_bit;
        if(reset_pending(before))after=(after&~std::uint64_t(255))|std::uint64_t(Reset::Cancelled);
        if(control.compare_exchange_weak(before,after,std::memory_order_acq_rel))return;
    }
}
Session *worker=nullptr; // owned exclusively by the non-RT server
Session *active=nullptr; // owned exclusively by the cyclic caller
std::uint64_t last_tick=0;
std::uint64_t stable_since=0;
bool io_sample_ready=false,io_target_aligned=false; // cyclic caller only
jog::Q stable_anchor=jog::Q::Zero();
int reported_state=int(jog::State::Sync),reported_reason=int(jog::Reason::None);
struct FaultSample {
    std::uint64_t us=0;
    int reason=0;
    std::int32_t actual[6]{},target[6]{};
} last_fault; // RT-only writer; published with the existing coherent status.
void capture_fault(const std::int32_t *actual,const std::int32_t *previous,
                   int reason,std::uint64_t now){
    if(!actual||!previous||!now)return; // Never fabricate missing source data.
    last_fault.us=now;last_fault.reason=reason;
    std::copy_n(actual,6,last_fault.actual);
    std::copy_n(previous,6,last_fault.target);
}
struct AtomicStatus {
    std::atomic<std::uint64_t> sequence{0},sampled_us{0};
    std::atomic<std::int32_t> actual[6]{};
    std::atomic<std::uint16_t> drive_states[6]{};
    std::atomic<std::int8_t> modes[6]{},displays[6]{};
    std::atomic<bool> communication_ready{false},initialized{false},ready{false};
    std::atomic<bool> locked{false},session{false};
    std::atomic<int> state{0},reason{0};
    std::atomic<std::uint64_t> fault_us{0};
    std::atomic<int> fault_reason{0};
    std::atomic<std::int32_t> fault_actual[6]{},fault_target[6]{};
} status;
static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
static_assert(std::atomic<std::int32_t>::is_always_lock_free);
static_assert(std::atomic<std::uint16_t>::is_always_lock_free);
static_assert(std::atomic<std::int8_t>::is_always_lock_free);
static_assert(std::atomic<int>::is_always_lock_free);
// Single RT writer. Atomic members avoid the data race of an ordinary struct
// behind a sequence counter. Sequential consistency also orders both reader
// sequence checks around every field load, with no reader lock or retry in RT.
struct PublishOnReturn {
    SpeedJogStatus sample;
    ~PublishOnReturn(){
        status.sequence.fetch_add(1);
        for(int j=0;j<6;++j){
            status.actual[j].store(sample.actual[j]);
            status.drive_states[j].store(sample.drive_states[j]);
            status.modes[j].store(sample.modes[j]);
            status.displays[j].store(sample.displays[j]);
            status.fault_actual[j].store(last_fault.actual[j]);
            status.fault_target[j].store(last_fault.target[j]);
        }
        status.sampled_us.store(sample.sampled_us);
        status.communication_ready.store(sample.communication_ready);
        status.initialized.store(sample.initialized);status.ready.store(sample.ready);
        status.locked.store(motion_locked());status.session.store(active!=nullptr);
        status.state.store(reported_state);status.reason.store(reported_reason);
        status.fault_us.store(last_fault.us);status.fault_reason.store(last_fault.reason);
        status.sequence.fetch_add(1);
    }
};
#ifdef SPEED_JOG_TESTING
int test_state=int(jog::State::Sync),test_reason=int(jog::Reason::None);
void (*before_commit)()=nullptr;
void (*before_reset_commit)()=nullptr;
std::uint64_t test_monotonic_us=0;
#endif

void disconnect(Session *s){
    s->disconnected.store(true,std::memory_order_release);
    axis_field_disconnect(s->field);
}
// RT only. retired.store is the last access to this session by the RT thread.
void retire(Session *s){
    disconnect(s);
    active=nullptr;
    published.store(nullptr,std::memory_order_release);
    s->retired.store(true,std::memory_order_release);
}
// Non-RT only. The production caller has already checked the peer UID using
// axis_field_accept. A busy session is rejected, never queued for later motion.
bool attach(int fd){
    if(worker||published.load())return false;
    // Also covers allocation/publication in flight. Reset never reads the
    // worker-owned pointer; the worker is the only writer of this lifetime bit.
    worker_present.store(true,std::memory_order_release);
    if(motion_locked()){worker_present.store(false,std::memory_order_release);return false;}
    auto *field=axis_field_open(fd);
    if(!field){worker_present.store(false,std::memory_order_release);return false;}
    auto *s=new(std::nothrow) Session(fd,field);
    if(!s||motion_locked()){
        delete s;axis_field_close(field);worker_present.store(false,std::memory_order_release);
        return false;
    }
    worker=s;
    published.store(s,std::memory_order_release);
    return true;
}
void pump(){
    Session *s=worker;
    if(!s)return;
    if(!s->retired.load(std::memory_order_acquire)&&
       !s->disconnected.load(std::memory_order_acquire)&&!axis_field_io(s->field))
        disconnect(s);
    // The worker is the only destructor. Neither a disconnect nor the end of
    // socket I/O grants permission to free an object still used for braking.
    if(s->retired.load(std::memory_order_acquire)){
        axis_field_close(s->field);
        close(s->fd);
        delete s;
        worker=nullptr;
        worker_present.store(false,std::memory_order_release);
    }
}
bool hard_fault(jog::Reason reason){
    return reason==jog::Reason::Feedback||reason==jog::Reason::Interlock||
           reason==jog::Reason::Following||reason==jog::Reason::Deadline||
           reason==jog::Reason::Unsynced||reason==jog::Reason::Settle||
           reason==jog::Reason::Geometry;
}
bool invalidated(jog::Reason reason){
    // A direction reaching a limit/fold stops under the same live session.
    // After measured standstill the next deliberate token may choose another
    // direction; continued heartbeats for the old token cannot resume motion.
    return reason!=jog::Reason::None&&reason!=jog::Reason::Released&&
           reason!=jog::Reason::Limit&&reason!=jog::Reason::Singular;
}
std::uint64_t current_monotonic_us(){
#ifdef SPEED_JOG_TESTING
    return test_monotonic_us;
#else
    timespec ts{};
    if(clock_gettime(CLOCK_MONOTONIC,&ts)!=0)return 0;
    return std::uint64_t(ts.tv_sec)*1000000+std::uint64_t(ts.tv_nsec)/1000;
#endif
}
bool service_reset(const std::int32_t *actual,const std::int32_t *previous,
                   bool ready,bool fresh,std::uint64_t now,const SpeedJogRuntimeRecovery *recovery){
    auto pending=control.load(std::memory_order_acquire);
    if(!reset_pending(pending))return false;
    const auto deadline=reset_deadline.load(std::memory_order_acquire);
    const auto issued=reset_issued.load(std::memory_order_acquire);
    const auto received_at=current_monotonic_us();
    Reset result=Reset::Success;
    if(now>=deadline||received_at>=deadline)result=Reset::Expired;
    else if(now<issued||!fresh||!received_at||received_at<now||received_at-now>3000)result=Reset::StaleFeedback;
    else if(active||published.load(std::memory_order_acquire)||worker_present.load(std::memory_order_acquire))
        result=Reset::SessionActive;
    // Core Fault also describes a rejected, never-started session. That is
    // diagnostic state, not a latched motion lock. An explicit reset may clear
    // either, but must pass the very same live/still/aligned checks below.
    else if(!(pending&lock_bit)&&reported_state!=int(jog::State::Fault))result=Reset::NotLocked;
    else if(!ready)result=Reset::NotReady;
    else if(!stable_since||now-stable_since<100000)result=Reset::Unstable;
    else {
        const auto q=jog::measured_radians(actual);
        const auto target=jog::measured_radians(previous);
        if((q-target).cwiseAbs().maxCoeff()>.0001)result=Reset::Following;
        else if(!jog::geometry_feedback_ok(q))result=Reset::Geometry;
    }
    if(result==Reset::Success){
#ifdef SPEED_JOG_TESTING
        if(before_reset_commit)before_reset_commit();
#endif
        // Read the same clock as the hardware owner, rather than extrapolating
        // from tick entry. This includes scheduling delay AFTER sampling but
        // BEFORE entering tick, as well as geometry work and RT preemption.
        const auto actual_now=current_monotonic_us();
        if(actual_now>=deadline)result=Reset::Expired;
        else if(!actual_now||actual_now<now||actual_now-now>3000)result=Reset::StaleFeedback;
        else if(active||published.load(std::memory_order_acquire)||worker_present.load(std::memory_order_acquire))
            result=Reset::SessionActive;
        else if(recovery&&!recovery->permitted(recovery->context))result=Reset::NotReady;
    }
    auto completed=(pending&~std::uint64_t(255))|std::uint64_t(result);
    if(result==Reset::Success)completed&=~lock_bit;
    const bool recovering=result==Reset::Success&&recovery;
    if(recovering)recovery_finishing.store(reset_id(pending),std::memory_order_release);
    if(control.compare_exchange_strong(pending,completed,std::memory_order_acq_rel)&&result==Reset::Success){
        if(recovering)recovery->commit(recovery->context,now);
        reported_state=int(jog::State::Sync);reported_reason=int(jog::Reason::None);
        stable_since=0;
#ifdef SPEED_JOG_TESTING
        test_state=reported_state;test_reason=reported_reason;
#endif
        if(recovering)recovery_finishing.store(0,std::memory_order_release);
        return recovering;
    }
    if(recovering)recovery_finishing.store(0,std::memory_order_release);
    return false;
}
}

void speed_jog_stop_request(){lock_motion();}

bool speed_jog_idle_before_gap(std::uint64_t sample){
    return last_tick&&sample>last_tick&&sample-last_tick<=3000&&
        io_sample_ready&&io_target_aligned&&stable_since&&last_tick>=stable_since&&
        last_tick-stable_since>=100000&&!motion_locked()&&!reset_pending(control.load())&&
        (reported_state==int(jog::State::Idle)||(!active&&reported_state==int(jog::State::Sync)));
}

void speed_jog_drop_idle_session(){
    // Revoke even an unconsumed start/upload. A session that has previously
    // moved must not survive the gap or be treated as currently moving.
    if(active&&reported_state==int(jog::State::Idle))retire(active);
}

bool speed_jog_idle_unchanged(const std::int32_t actual[6],const std::int32_t previous[6]){
    // Unready ticks reset stable_since, but leave the last good anchor intact.
    const auto q=jog::measured_radians(actual);
    return (q-stable_anchor).cwiseAbs().maxCoeff()<=.000025&&
           (q-jog::measured_radians(previous)).cwiseAbs().maxCoeff()<=.0001;
}

void speed_jog_restore_lock(int reason){
    lock_motion();reported_state=int(jog::State::Fault);reported_reason=reason;
    stable_since=0;
}

std::uint64_t speed_jog_request_reset(std::uint64_t now,std::uint64_t deadline){
    if(reset_producer.test_and_set(std::memory_order_acquire))return 0;
    auto before=control.load(std::memory_order_acquire);
    if(reset_pending(before)||recovery_finishing.load(std::memory_order_acquire)){
        reset_producer.clear(std::memory_order_release);return 0;
    }
    auto id=next_reset.fetch_add(1,std::memory_order_relaxed)&request_mask;
    if(!id)id=next_reset.fetch_add(1,std::memory_order_relaxed)&request_mask;
    const auto result=(!now||deadline<=now||deadline-now>1000000)?Reset::InvalidRequest:Reset::Pending;
    reset_issued.store(now,std::memory_order_relaxed);reset_deadline.store(deadline,std::memory_order_relaxed);
    const auto request=(id<<8)|std::uint64_t(result);
    while(!control.compare_exchange_weak(before,(before&lock_bit)|request,std::memory_order_release)){}
    reset_producer.clear(std::memory_order_release);
    return id;
}
SpeedJogResetResult speed_jog_reset_result(std::uint64_t id){
    if(!id)return Reset::Busy;
    const auto current=control.load(std::memory_order_acquire);
    if(reset_id(current)!=id)return Reset::Unknown;
    if(reset_code(current)==Reset::Success&&recovery_finishing.load(std::memory_order_acquire)==id)return Reset::Pending;
    return reset_code(current);
}
bool speed_jog_cancel_reset(std::uint64_t id){
    auto before=control.load(std::memory_order_acquire);
    while(id&&reset_id(before)==id&&reset_pending(before)){
        const auto after=(before&~std::uint64_t(255))|std::uint64_t(Reset::Cancelled);
        if(control.compare_exchange_weak(before,after,std::memory_order_acq_rel))return true;
    }
    return false;
}

bool speed_jog_read_status(SpeedJogStatus *out){
    if(!out)return false;
    for(int attempt=0;attempt<4;++attempt){
        const auto before=status.sequence.load();
        if(!before)return false;
        if(before&1)continue;
        SpeedJogStatus sample;
        for(int j=0;j<6;++j){
            sample.actual[j]=status.actual[j].load();
            sample.drive_states[j]=status.drive_states[j].load();
            sample.modes[j]=status.modes[j].load();
            sample.displays[j]=status.displays[j].load();
            sample.fault_actual[j]=status.fault_actual[j].load();
            sample.fault_target[j]=status.fault_target[j].load();
        }
        sample.sampled_us=status.sampled_us.load();
        sample.communication_ready=status.communication_ready.load();
        sample.initialized=status.initialized.load();sample.ready=status.ready.load();
        sample.locked=status.locked.load();sample.session=status.session.load();
        sample.state=status.state.load();sample.reason=status.reason.load();
        sample.fault_us=status.fault_us.load();sample.fault_reason=status.fault_reason.load();
        if(before==status.sequence.load()){*out=sample;return true;}
    }
    return false;
}

bool speed_jog_gripper_permitted(std::uint64_t sampled_us){
    if(!sampled_us||sampled_us!=last_tick||!io_sample_ready||!io_target_aligned||
       motion_locked()||!stable_since||sampled_us<stable_since||sampled_us-stable_since<100000)
        return false;
    if(active&&reported_state!=int(jog::State::Idle))return false;
    if(!active&&reported_state!=int(jog::State::Sync)&&reported_state!=int(jog::State::Idle))return false;
    const auto now=current_monotonic_us();
    return now>=sampled_us&&now-sampled_us<=3000;
}

bool speed_jog_tick(const std::int32_t actual[6],const std::int32_t previous[6],
                    const std::uint16_t states[6],const std::int8_t modes[6],
                    const std::int8_t displays[6],bool communication_ready,
                    bool initialized,std::uint64_t now_us,std::int32_t targets[6],
                    const SpeedJogRuntimeRecovery *recovery){
    const bool clock_ok=now_us&&(!last_tick||now_us>last_tick);
    const bool fresh=clock_ok&&(!last_tick||now_us-last_tick<=3000);
    last_tick=now_us;
    bool physical_ready=actual&&previous&&states&&modes&&displays&&targets&&communication_ready&&clock_ok;
    if(physical_ready)for(int j=0;j<6;++j)
        physical_ready=physical_ready&&((states[j]&0x006f)==0x0027)&&modes[j]==8&&displays[j]==8;
    const bool recovery_eligible=!initialized&&recovery&&recovery->permitted&&recovery->commit&&
        recovery->permitted(recovery->context);
    const bool reset_ready=physical_ready&&(initialized||recovery_eligible);
    bool ready=physical_ready&&initialized;
    io_sample_ready=ready&&fresh;
    io_target_aligned=ready&&
        (jog::measured_radians(actual)-jog::measured_radians(previous)).cwiseAbs().maxCoeff()<=.0001;
    const auto arrival=current_monotonic_us();
    if(reset_ready&&fresh&&arrival>=now_us&&arrival-now_us<=3000){
        const auto q=jog::measured_radians(actual);
        if(!stable_since||(q-stable_anchor).cwiseAbs().maxCoeff()>.000025){
            stable_anchor=q;stable_since=now_us;
        }
    }else stable_since=0;
    PublishOnReturn report{};
    report.sample.sampled_us=now_us;report.sample.communication_ready=communication_ready;
    report.sample.initialized=initialized;report.sample.ready=ready;
    if(actual)std::copy_n(actual,6,report.sample.actual);
    if(states)std::copy_n(states,6,report.sample.drive_states);
    if(modes)std::copy_n(modes,6,report.sample.modes);
    if(displays)std::copy_n(displays,6,report.sample.displays);
    if(!active){
        active=published.load(std::memory_order_acquire);
        if(active){reported_state=int(jog::State::Sync);reported_reason=int(jog::Reason::None);}
    }
    Session *s=active;
    if(service_reset(actual,previous,reset_ready,fresh,now_us,recovery_eligible?recovery:nullptr)){
        initialized=true;ready=physical_ready;
        report.sample.initialized=true;report.sample.ready=ready;
        io_sample_ready=ready&&fresh;
        io_target_aligned=ready&&(jog::measured_radians(actual)-jog::measured_radians(previous)).cwiseAbs().maxCoeff()<=.0001;
    }
    if(motion_locked()){
        reported_state=int(jog::State::Fault);
        if(reported_reason==int(jog::Reason::None))reported_reason=int(jog::Reason::Interlock);
        if(s){capture_fault(actual,previous,reported_reason,now_us);retire(s);}
        return false;
    }
    if(!s)return false; // default: publish measured status, never write a target
    if(!ready){
        // Retain the existing PDO target. Do not replace it with measured
        // position, a historical target, or an unverified planner proposal.
        // Normal startup can accept a local connection before the drives are
        // ready. Reject that unused session; do not permanently lock startup.
        // Once this session has submitted a target, loss remains a hard fault.
        if(s->has_written)lock_motion();
        reported_state=int(s->has_written?jog::State::Fault:jog::State::Sync);
        reported_reason=int(jog::Reason::Interlock);
        if(s->has_written)capture_fault(actual,previous,reported_reason,now_us);
#ifdef SPEED_JOG_TESTING
        test_state=int(s->has_written?jog::State::Fault:jog::State::Sync);
        test_reason=int(jog::Reason::Interlock);
#endif
        retire(s);return false;
    }
    axis_feedback feedback{};
    std::copy_n(actual,6,feedback.actual);
    std::copy_n(previous,6,feedback.previous); // actual current PDO 607A
    feedback.monotonic_us=feedback.measured_us=now_us;
    feedback.feedback_valid=feedback.target_synced=feedback.drives_ready=1;
    // A failed connection revokes forward intent through axis_field. Keeping
    // this software permit true allows its already-running brake to finish.
    feedback.manual_permit=1;
    axis_output out{};
    int valid=axis_field_step(s->field,&feedback,&out);
#ifdef SPEED_JOG_TESTING
    if(before_commit)before_commit();
#endif
    if(motion_locked()){
        reported_state=int(jog::State::Fault);reported_reason=int(jog::Reason::Interlock);
        capture_fault(actual,previous,reported_reason,now_us);
        retire(s);return false;
    }
    if(valid&&out.state==int(jog::State::Moving)&&!axis_field_motion_current(s->field))
        valid=axis_field_cancel_step(s->field,&feedback,&out);
    // This is the commit boundary. A release arriving after this check is
    // handled next cycle; braking is never gated by motion_current().
    const auto state=jog::State(out.state);
    const auto reason=jog::Reason(out.reason);
    reported_state=out.state;reported_reason=out.reason;
#ifdef SPEED_JOG_TESTING
    test_state=out.state;test_reason=out.reason;
#endif
    // Rejecting the initial Sync sample did not submit motion. Preserve its
    // Fault/reason as a recoverable diagnostic without inventing a lock. The
    // published `locked` bit, not state==Fault, is the latched-lock authority.
    if(hard_fault(reason)&&s->has_written)lock_motion();
    if(invalidated(reason))disconnect(s);
    if(!valid||state==jog::State::Fault||motion_locked()){
        // A normal idle disconnect can return invalid/Sync with reason None;
        // it retires the session but is not a new fault-trigger sample.
        if(state==jog::State::Fault||motion_locked()||(!valid&&invalidated(reason)))
            capture_fault(actual,previous,out.reason,now_us);
        retire(s);return false;
    }
    const bool write=state==jog::State::Moving||state==jog::State::Braking||
                     state==jog::State::Settling;
    if(write){std::copy_n(out.next,6,targets);s->has_written=true;}
    axis_field_publish(s->field,&feedback,&out);
    if(!write&&s->disconnected.load(std::memory_order_acquire))retire(s);
    return write;
}

int speed_jog_prepare_server(std::uint32_t operator_uid){
    return axis_field_listener(operator_uid);
}

int speed_jog_run_server(int listener,std::uint32_t operator_uid){
    if(listener<0||!operator_uid||operator_uid==UINT32_MAX){
        if(listener>=0)close(listener);
        errno=EINVAL;
        return -1;
    }
    for(;;){
        // Drain/reject reconnects before reaping the old session. A connection
        // attempted during braking must never become a deferred permission.
        for(int n=0;n<8;++n){
            const int fd=axis_field_accept(listener,operator_uid);
            if(fd<0)break;
            if(!attach(fd))close(fd);
        }
        pump();
        pollfd event{listener,POLLIN,0};
        const int result=poll(&event,1,1);
        if((result<0&&errno!=EINTR)||(event.revents&(POLLERR|POLLNVAL|POLLHUP))){
            speed_jog_stop_request();
            // The cyclic task must acknowledge retirement before destruction.
            while(worker){pump();poll(nullptr,0,1);}
            close(listener);
            return -1;
        }
    }
}

int speed_jog_start_server(std::uint32_t operator_uid){
    const int listener=speed_jog_prepare_server(operator_uid);
    return listener<0?-1:speed_jog_run_server(listener,operator_uid);
}

#ifdef SPEED_JOG_TESTING
bool speed_jog_test_attach(int fd){return attach(fd);}
void speed_jog_test_io(){pump();}
bool speed_jog_test_busy(){return worker!=nullptr;}
bool speed_jog_test_locked(){return motion_locked();}
int speed_jog_test_state(){return test_state;}
int speed_jog_test_reason(){return test_reason;}
void speed_jog_test_before_commit(void (*hook)()){before_commit=hook;}
void speed_jog_test_before_reset_commit(void (*hook)()){before_reset_commit=hook;}
void speed_jog_test_set_monotonic_us(std::uint64_t now_us){test_monotonic_us=now_us;}
void speed_jog_test_reset(){
    // Tests may reset only once the RT thread has retired the old session and
    // the non-RT worker has destroyed it. This API does not exist in production.
    if(worker||active||published.load()||worker_present.load())__builtin_trap();
    control.store(std::uint64_t(Reset::Unknown));last_tick=0;before_commit=nullptr;
    recovery_finishing.store(0);
    stable_since=0;before_reset_commit=nullptr;
    io_sample_ready=io_target_aligned=false;
    test_monotonic_us=0;
    status.sequence.store(0);
    last_fault={}; // Offline harness isolation only; production reset retains it.
    reported_state=int(jog::State::Sync);reported_reason=int(jog::Reason::None);
    test_state=int(jog::State::Sync);test_reason=int(jog::Reason::None);
}
#endif
