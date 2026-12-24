#include "controller.h"
#include "roscomm.hpp"
#include "program.hpp"
#include <algorithm>
#include <new>
#include <cstring>
struct axis_jog {
    jog::CyclicTask task;
    jog::Decoder decoder;
    // Gesture IDs belong to the connection, not to the current permit window.
    jog::Time retired=0,last_inhibit=0;
    bool failed=false;
    const jog::Program *program=nullptr;
};
extern "C" axis_jog *axis_jog_create(void){return new(std::nothrow) axis_jog{};}
extern "C" void axis_jog_destroy(axis_jog *ctx){delete ctx;}
extern "C" void axis_jog_checkpoint(axis_jog *dest,const axis_jog *source){
    if(dest&&source)*dest=*source;
}
extern "C" void axis_jog_bind_program(axis_jog *ctx,const void *program){
    if(ctx)ctx->program=static_cast<const jog::Program*>(program);
}
extern "C" int axis_jog_observe(const int32_t actual[6],uint64_t now_us,uint64_t measured_us,
        uint8_t valid,axis_output *result){
    if(!result)return 0;
    *result={};
    result->state=int(jog::State::Sync);
    if(!actual||valid!=1||!measured_us||measured_us>now_us||now_us-measured_us>3000){
        result->reason=int(jog::Reason::Feedback);return 0;
    }
    const auto msg=jog::feedback(jog::measured_radians(actual));
    std::memcpy(result->ros_joint_state,&msg,sizeof msg);
    result->feedback_valid=1;
    return 1;
}
extern "C" int axis_jog_cycle(axis_jog *ctx,const axis_feedback *sample,
        const uint8_t *command,uint32_t length,uint8_t session_alive,axis_output *result){
    if(!result){if(ctx)ctx->failed=true;return 0;}
    *result={};result->stop_requested=1;
    if(!ctx||ctx->failed||!sample){
        if(ctx)ctx->failed=true;
        result->state=int(jog::State::Fault);
        result->reason=int(jog::Reason::Feedback);
        return 0;
    }
    jog::Command c{};
    const bool present=command!=nullptr||length;
    if(session_alive!=1||ctx->decoder.invalid){
        c.action=jog::Action::Lost;
    }else if(present){
        if(!command||length!=sizeof(jog::JogFrame)||
            ctx->decoder.push(reinterpret_cast<const char*>(command),length,c)!=length){
            ctx->decoder.invalid=true;
            c.action=jog::Action::Lost;
        }
    }
    // No actuator request during startup / reconnect. The observer does not
    // even read the old target array. Loss of permission during execution
    // instead goes through the controller's latched fault path below.
    if(c.frame==jog::Frame::Program&&ctx->program&&ctx->program->id()==c.program_id)
        c.program=ctx->program;
    const auto state=ctx->task.controller.status().state;
    if((state==jog::State::Sync||state==jog::State::Idle)&&
        (session_alive!=1||sample->manual_permit!=1||sample->drives_ready!=1||
         sample->target_synced!=1)){
        if(state==jog::State::Idle){
            ctx->retired+=ctx->task.controller.status().token;
            ctx->task=jog::CyclicTask{};
        }
        // If a new press coincided with loss of permission, consume its ID
        // but never keep its intent for the next synchronization window.
        if((c.action==jog::Action::Start||c.action==jog::Action::Stop)&&
           c.token&&c.token==ctx->retired+1)ctx->retired=c.token;
        ctx->last_inhibit=std::max(ctx->last_inhibit,sample->monotonic_us);
        axis_jog_observe(sample->actual,sample->monotonic_us,sample->measured_us,
                         sample->feedback_valid,result);
        result->press=ctx->retired;
        result->stop_requested=1;
        return 0;
    }
    jog::ServoSample s;
    std::copy_n(sample->actual,6,s.actual);
    std::copy_n(sample->previous,6,s.target);
    s.sample_us=sample->measured_us;s.now_us=sample->monotonic_us;
    s.valid=sample->feedback_valid==1;
    s.synchronized=sample->target_synced==1;
    s.permitted=sample->manual_permit==1;
    s.enabled=sample->drives_ready==1;
    // The freshly synchronized controller starts its local numbering at zero.
    // Stale starts and renewals are invalid, even if their echo is still recent.
    c.token=c.token>ctx->retired?c.token-ctx->retired:0;
    if((c.action==jog::Action::Start||c.action==jog::Action::Continue)&&
       c.issued<=ctx->last_inhibit)c.token=0;
    const auto out=ctx->task.cycle(s,c);
    result->press=ctx->retired+out.state.token;
    result->state=int(out.state.state);
    result->reason=int(out.state.reason);
    result->feedback_valid=out.feedback.header.msg_type==ROS_MSG_TYPE_JOINT;
    if(result->feedback_valid)std::memcpy(result->ros_joint_state,&out.feedback,sizeof out.feedback);
    result->target_valid=out.valid;
    result->stationary=out.valid&&out.state.state==jog::State::Idle&&ctx->task.controller.settled();
    result->stop_requested=!out.valid;
    if(out.valid)std::copy_n(out.next,6,result->next);
    return result->target_valid;
}
