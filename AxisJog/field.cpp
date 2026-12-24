#include "field.h"
#include "roscomm.hpp"
#include "program.hpp"
#include <atomic>
#include <cerrno>
#include <new>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/stat.h>
#include <algorithm>
#include <memory>
namespace {
using Clock=jog::Time;
struct Status {
    Clock measured,press;
    int32_t state,reason,ready,valid;
    int32_t actual[6];
};
// Status transmitted over the local IPC socket. Only measured values leave
// the owner. No power, permit, setpoint, or targets can enter via this packet.
struct Wire {
    Clock t,press;
    int32_t state,reason,ready,valid;
    double q[6],xyz[3];
};
struct ProgramAck {ROS_msg_header header;jog::Time id,count;};
constexpr int tool_type=0x4a470120;
struct ToolPacket {ROS_msg_header header;double xyz_m[3];};
static_assert(sizeof(ToolPacket)==40);
static_assert(sizeof(ProgramAck)==32);
static_assert(sizeof(Wire)==104 && std::atomic_bool::is_always_lock_free,"unsupported host");
constexpr unsigned fresh_slot=4;
static_assert(std::atomic<unsigned>::is_always_lock_free);
bool permitted(const axis_feedback& s){
    return s.feedback_valid==1&&s.manual_permit==1&&s.drives_ready==1&&s.target_synced==1;
}
bool actionable(const Status& s){
    return s.valid&&((s.state==int(jog::State::Idle)&&s.ready)||s.state==int(jog::State::Moving));
}
}
struct axis_field {
    explicit axis_field(int descriptor):fd(descriptor){}
    double tool_m[3]{};
    std::atomic_bool bound{false};
    bool received_packet=false; // IO thread only
    int fd;
    axis_jog *core=axis_jog_create();
    axis_jog *before=axis_jog_create();
    uint64_t cancellable=0;
    std::atomic_bool ended{false},pending{false};
    std::atomic<Clock> release{0};
    // Only the cyclic task writes this boundary. No echo from before a
    // withdrawal is admissible, even if the worker missed that entire window.
    std::atomic<Clock> revoked_through{0};
    // A final point renewal may cross a natural arrival in transit. Discard
    // only renewals of the retired token, never a new start or a release.
    std::atomic<Clock> completed{0};
    // A limit/singularity retires only that direction's token. Its in-flight
    // renewals are harmlessly discarded while braking and after standstill;
    // every new Start still needs a fresh actionable Idle acknowledgement.
    std::atomic<Clock> stopped_direction{0};
    static_assert(std::atomic<Clock>::is_always_lock_free);
    jog::JogFrame command{};
    // Worker builds/validates at idle. Committed objects remain immutable and
    // alive until the RT owner has retired this entire session.
    std::unique_ptr<jog::Program> draft;
    std::array<std::unique_ptr<jog::Program>,8> programs;
    unsigned program_count=0;
    std::atomic<const jog::Program*> program{nullptr};
    // Single-producer/single-consumer latest value. The producer and consumer
    // each own one slot; only the middle slot can be exchanged. A slow reader
    // never prevents the next cycle from superseding an unsent ready frame.
    Status slots[3]{};
    std::atomic<unsigned> middle{1};
    // Only the non-realtime worker sees these.
    unsigned reading=2;
    Clock echoed[7]{},serial=0;
    // Only the cyclic task sees these.
    unsigned writing=0;
    Clock sent=0,last_press=0;
    Clock used_program=0; // RT-only: an upload grants at most one new run
    int last_state=-1;
    bool ready=false;
};
namespace {
bool stopped_renewal(const axis_field *p,const jog::JogFrame& frame){
    return frame.header.msg_type==jog::command_type&&frame.action==int(jog::Action::Continue)&&
           frame.token&&frame.token==p->stopped_direction.load();
}
}
extern "C" int axis_field_listener(uint32_t uid){
    struct stat st{};
    if(geteuid()!=0||uid==0||uid==UINT32_MAX||
       lstat("/run/axis-jog",&st)||!S_ISDIR(st.st_mode)||st.st_uid||(st.st_mode&0022))return -1;
    const int fd=socket(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC|SOCK_NONBLOCK,0);
    if(fd<0)return -1;
    sockaddr_un addr{};addr.sun_family=AF_UNIX;
    std::strcpy(addr.sun_path,"/run/axis-jog/owner.sock");
    // Never unlink someone else's endpoint or change an existing listener.
    if(bind(fd,reinterpret_cast<const sockaddr*>(&addr),sizeof addr)){
        close(fd);return -1;
    }
    // The dedicated runtime directory group is set by the site service.
    if(chown(addr.sun_path,0,st.st_gid)||chmod(addr.sun_path,0660)||listen(fd,1)){
        close(fd);unlink(addr.sun_path);return -1;
    }
    return fd;
}
extern "C" int axis_field_accept(int listener,uint32_t uid){
    const int fd=accept4(listener,nullptr,nullptr,SOCK_CLOEXEC|SOCK_NONBLOCK);
    if(fd<0)return -1;
    ucred peer{};socklen_t n=sizeof peer;
    if(!uid||getsockopt(fd,SOL_SOCKET,SO_PEERCRED,&peer,&n)||peer.uid!=uid){
        close(fd);return -1;
    }
    return fd;
}
extern "C" axis_field *axis_field_open(int fd){
    sockaddr_un peer{};socklen_t n=sizeof peer;
    int type=0;socklen_t k=sizeof type;
    if(getpeername(fd,reinterpret_cast<sockaddr*>(&peer),&n)!=0||peer.sun_family!=AF_UNIX||
       getsockopt(fd,SOL_SOCKET,SO_TYPE,&type,&k)!=0||type!=SOCK_SEQPACKET)return nullptr;
    auto *p=new(std::nothrow) axis_field(fd);
    if(p&&(!p->core||!p->before)){axis_field_close(p);return nullptr;}
    return p;
}
extern "C" void axis_field_close(axis_field *p){
    if(p){axis_jog_destroy(p->before);axis_jog_destroy(p->core);delete p;}
}
extern "C" void axis_field_disconnect(axis_field *p){
    if(p)p->ended.store(true);
}
extern "C" int axis_field_motion_current(axis_field *p){
    return p&&!p->ended.load()&&!p->release.load();
}
extern "C" int axis_field_io(axis_field *p){
    if(!p||p->ended.load())return 0;
    jog::ToolScope scope(p->bound.load()?p->tool_m:nullptr);
    const auto fail=[p](){p->ended.store(true);return 0;};
    // Do not expose a start halfway through draining the current batch.
    // The cyclic thread may run between *any* two recv calls. Publish a
    // release immediately, but stage forward intent until the drain ends.
    jog::JogFrame frame{},staged{};
    bool staged_motion=false;
    Clock released=0;
    for(int i=0;i<8;++i){
        std::array<char,sizeof(jog::ProgramNodeFrame)> raw{};
        const auto n=recv(p->fd,raw.data(),raw.size(),MSG_DONTWAIT|MSG_TRUNC);
        if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK))break;
        if(!p->received_packet&&n==ssize_t(sizeof(ToolPacket))){
            ToolPacket tool{};std::memcpy(&tool,raw.data(),sizeof tool);
            if(tool.header.msg_length!=36||tool.header.msg_type!=tool_type||
               tool.header.comm_type!=ROS_COM_TYPE_SRV_REQ||tool.header.reply_code)return fail();
            for(double v:tool.xyz_m)if(!std::isfinite(v))return fail();
            std::copy_n(tool.xyz_m,3,p->tool_m);
            p->received_packet=true;
            p->bound.store(true);
            std::fill_n(p->echoed,7,0);
            tool.header.comm_type=ROS_COM_TYPE_SRV_REPLY;
            return send(p->fd,&tool,sizeof tool,MSG_NOSIGNAL|MSG_DONTWAIT)==ssize_t(sizeof tool)?1:fail();
        }
        p->received_packet=true;
        if(n!=ssize_t(sizeof frame)&&n!=ssize_t(sizeof(jog::ProgramNodeFrame)))return fail();
        ROS_msg_header header{};std::memcpy(&header,raw.data(),sizeof header);
        const bool upload=header.msg_type==jog::program_begin_type||
                          header.msg_type==jog::program_node_type||header.msg_type==jog::program_commit_type;
        if(upload){
            const auto& measured=p->slots[p->reading];
            if(!measured.valid||!measured.ready||measured.state!=int(jog::State::Idle)||
               staged_motion||p->pending.load()||p->release.load()||released||
               header.msg_length!=n-4||header.comm_type!=ROS_COM_TYPE_SRV_REQ||header.reply_code)
                return fail();
            if(header.msg_type==jog::program_node_type){
                if(n!=ssize_t(sizeof(jog::ProgramNodeFrame))||!p->draft)return fail();
                jog::ProgramNodeFrame node{};std::memcpy(&node,raw.data(),sizeof node);
                if(node.program_id!=p->draft->id()||node.index!=p->draft->filled())return fail();
                jog::ProgramNode value;value.t=node.time_us;
                value.q=Eigen::Map<const jog::Q>(node.q);value.v=Eigen::Map<const jog::Q>(node.v);
                if(!p->draft->append(value))return fail();
            }else{
                if(n!=ssize_t(sizeof frame))return fail();
                std::memcpy(&frame,raw.data(),sizeof frame);
                if(!frame.token||frame.token>=(jog::Time(1)<<53)||frame.sequence<2||
                   frame.sequence>jog::Program::maximum_nodes||frame.echo_us||frame.action||frame.frame||
                   frame.axis||frame.sign||frame.speed||frame.reserved)return fail();
                if(header.msg_type==jog::program_begin_type){
                    if(p->draft||p->program_count==p->programs.size())return fail();
                    for(unsigned k=0;k<p->program_count;++k)if(p->programs[k]->id()==frame.token)return fail();
                    p->draft.reset(new(std::nothrow) jog::Program(frame.token,unsigned(frame.sequence)));
                    if(!p->draft)return fail();
                }else{
                    if(!p->draft||p->draft->id()!=frame.token||p->draft->size()!=frame.sequence||
                       !p->draft->finish())return fail();
                    const auto *ready=p->draft.get();
                    p->programs[p->program_count++]=std::move(p->draft);
                    p->program.store(ready);
                    const ProgramAck ack{{28,jog::program_commit_type,ROS_COM_TYPE_SRV_REPLY,0},ready->id(),ready->size()};
                    if(send(p->fd,&ack,sizeof ack,MSG_NOSIGNAL|MSG_DONTWAIT)!=ssize_t(sizeof ack))return fail();
                }
            }
            continue;
        }
        if(n!=ssize_t(sizeof frame)||p->draft)return fail();
        std::memcpy(&frame,raw.data(),sizeof frame);
        jog::Decoder d;jog::Command c;
        d.push(reinterpret_cast<const char*>(&frame),sizeof frame,c);
        if(d.invalid||c.action==jog::Action::Lost)return fail();
        if(c.action==jog::Action::Stop){
            const Clock pending_stop=p->release.load();
            if(!c.token||(released&&released!=c.token)||(pending_stop&&pending_stop!=c.token)||
               (staged_motion&&staged.token!=c.token)||
               (p->pending.load()&&p->command.token!=c.token))return fail();
            released=c.token;
            p->release.store(released);
            std::fill_n(p->echoed,7,0);
            continue;
        }
        if(stopped_renewal(p,frame))continue;
        if(staged_motion||released||p->pending.load()||p->release.load()||c.issued<=p->revoked_through.load()||
           std::find(std::begin(p->echoed),std::end(p->echoed),c.issued)==std::end(p->echoed)){
            if((c.frame==jog::Frame::Point||c.frame==jog::Frame::Program)&&c.action==jog::Action::Continue&&c.token==p->completed.load())continue;
            return fail();
        }
        staged=frame;
        staged_motion=true;
    }
    if(staged_motion&&!released){
        if(stopped_renewal(p,staged)){
            // RT may retire this token after worker validation in this drain.
        }else if(!axis_field_motion_current(p)||staged.echo_us<=p->revoked_through.load()){
            if((staged.header.msg_type!=jog::point_type&&staged.header.msg_type!=jog::program_type)||staged.sequence<=1||staged.token!=p->completed.load())return fail();
        }else{
            p->command=staged;
            p->pending.store(true);
        }
    }
    if(p->middle.load()&fresh_slot){
        p->reading=p->middle.exchange(p->reading)&~fresh_slot;
        const auto& s=p->slots[p->reading];
        Wire w{s.measured,s.press,s.state,s.reason,s.ready,s.valid,{},{}};
        if(s.valid){
            const auto q=jog::measured_radians(s.actual);
            const auto pose=jog::tcp(q);
            std::copy_n(q.data(),6,w.q);
            for(int i=0;i<3;++i)w.xyz[i]=pose.p(i)*1000;
        }
        if(p->ended.load())return 0;
        if(actionable(s)&&(p->release.load()||w.t<=p->revoked_through.load()))return 1;
        if(send(p->fd,&w,sizeof w,MSG_NOSIGNAL|MSG_DONTWAIT)!=ssize_t(sizeof w))return fail();
        if(actionable(s)&&w.t>p->revoked_through.load())p->echoed[p->serial++%7]=w.t;
        else std::fill_n(p->echoed,7,0);
    }
    return 1;
}
extern "C" int axis_field_step(axis_field *p,const axis_feedback *s,axis_output *out){
    if(!out){if(p)p->ended.store(true);return 0;}
    if(!p||!s){if(p)p->ended.store(true);*out={};out->stop_requested=1;return 0;}
    if(!permitted(*s))p->revoked_through.store(std::max(p->revoked_through.load(),s->measured_us));
    jog::JogFrame frame{};
    bool has=p->pending.load();
    jog::ToolScope scope(p->bound.load()?p->tool_m:nullptr);
    if(has){frame=p->command;p->pending.store(false);}
    if(has&&stopped_renewal(p,frame))has=false;
    if(has&&(frame.header.msg_type==jog::point_type||frame.header.msg_type==jog::program_type)&&frame.sequence>1&&frame.token==p->completed.load())has=false;
    const auto token=p->release.exchange(0);
    if(token){
        p->pending.store(false);
        // Even an overtaken start that never left Idle retires older echoes.
        // Keep this cycle's new idle acknowledgement eligible for a new press.
        if(s->measured_us)
            p->revoked_through.store(std::max(p->revoked_through.load(),s->measured_us-1));
        frame={};frame.header={60,jog::command_type,ROS_COM_TYPE_SRV_REQ,0};
        frame.action=int(jog::Action::Stop);frame.token=token;has=true;
    }
    // A command can cross the revocation between worker validation and this
    // cycle. Let the normal inhibited path retire coincident press IDs, but
    // never accept an old echo after permission returns.
    // The worker only queues forward commands. In a point frame the first
    // payload word is J1, and can numerically equal the legacy stop action.
    if(has&&!token&&permitted(*s)&&
       frame.echo_us<=p->revoked_through.load())p->ended.store(true);
    // Controller checks timestamps again against its current monotonic time.
    const auto *program=p->program.load();
    if(has&&frame.header.msg_type==jog::program_type&&frame.sequence==1){
        const Clock id=std::uint32_t(frame.action)|(Clock(std::uint32_t(frame.frame))<<32);
        if(!program||program->id()!=id||p->used_program==id)p->ended.store(true);
        else p->used_program=id;
    }
    axis_jog_bind_program(p->core,program);
    const bool active=!p->ended.load();
    axis_jog_checkpoint(p->before,p->core);
    const int ok=axis_jog_cycle(p->core,s,has?reinterpret_cast<const uint8_t*>(&frame):nullptr,
                                    has?sizeof frame:0,active,out);
    p->cancellable=ok&&out->state==int(jog::State::Moving)?s->measured_us:0;
    return ok;
}
extern "C" int axis_field_cancel_step(axis_field *p,const axis_feedback *s,axis_output *out){
    if(!p||!s||!out||!p->cancellable||p->cancellable!=s->measured_us||axis_field_motion_current(p)){
        if(p)p->ended.store(true);
        if(out){*out={};out->stop_requested=1;out->state=int(jog::State::Fault);}
        return 0;
    }
    p->cancellable=0;
    axis_jog_checkpoint(p->core,p->before);
    return axis_field_step(p,s,out);
}
extern "C" void axis_field_publish(axis_field *p,const axis_feedback *s,const axis_output *out){
    if(p)p->cancellable=0;
    if(!p||!s||!out||p->ended.load())return;
    const bool valid=s->feedback_valid==1&&out->feedback_valid==1;
    const bool grant=valid&&permitted(*s);
    const bool ready=grant&&out->state==int(jog::State::Idle)&&out->stationary==1;
    const int state=!grant&&(out->state==int(jog::State::Idle)||out->state==int(jog::State::Moving))
                 ?int(jog::State::Sync):out->state;
    if(state==int(jog::State::Settling)&&out->reason==int(jog::Reason::Released))
        p->completed.store(out->press);
    if((state==int(jog::State::Braking)||state==int(jog::State::Settling)||state==int(jog::State::Idle))&&
       (out->reason==int(jog::Reason::Limit)||out->reason==int(jog::Reason::Singular)))
        p->stopped_direction.store(out->press);
    if(!ready&&state!=int(jog::State::Moving))
        p->revoked_through.store(std::max(p->revoked_through.load(),s->measured_us));
    if(!p->sent||s->monotonic_us-p->sent>=20000||state!=p->last_state||ready!=p->ready||out->press!=p->last_press){
        auto& next=p->slots[p->writing];
        next={s->measured_us,out->press,state,out->reason,int(ready),int(valid),{}};
        if(valid)std::copy_n(s->actual,6,next.actual);
        p->sent=s->monotonic_us;p->last_state=state;p->ready=ready;p->last_press=out->press;
        p->writing=p->middle.exchange(p->writing|fresh_slot)&~fresh_slot;
    }
}
