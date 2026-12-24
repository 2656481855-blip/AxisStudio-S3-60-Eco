#include "power_service.hpp"
#include "entry_support.hpp"
#include "speed_jog.hpp"
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace {
constexpr const char *endpoint="/run/axis-jog/servo-power.sock";
std::atomic<bool> requested{false},acknowledged{false};
std::atomic<bool> final_state_persisted{false};
std::atomic<bool> previous_lock{false};
std::atomic<int> previous_reason{0};
std::atomic<int> phase{int(power::Phase::Idle)},issue{0};
std::atomic<std::uint64_t> issued{0},confirmed_at{0};
power::Sequence sequence; // sole cyclic-thread owner
void answer(int fd,bool ok,const char *error=""){
    char data[320];
    const int n=ok?std::snprintf(data,sizeof data,"{\"ok\":true,\"pid\":%d,\"disabled_confirmed\":true}",int(getpid())):
        std::snprintf(data,sizeof data,"{\"ok\":false,\"pid\":%d,\"error\":\"%s\"}",int(getpid()),error);
    if(n>0&&n<int(sizeof data))send(fd,data,std::size_t(n),MSG_NOSIGNAL);
}
void serve(int fd){
    pollfd event{fd,POLLIN,0};
    if(poll(&event,1,500)<=0||!(event.revents&POLLIN))return;
    char input[32]{};
    if(recv(fd,input,sizeof input,0)!=13||std::memcmp(input,"DISABLE_EXIT\n",13)){
        answer(fd,false,"invalid command");return;
    }
    if(requested.load(std::memory_order_acquire)){
        answer(fd,false,"disable request already consumed");return;
    }
    SpeedJogStatus state{};
    const auto now=axis_clock_us();
    if(!speed_jog_read_status(&state)||state.session||!state.communication_ready||
       !state.sampled_us||now<state.sampled_us||now-state.sampled_us>3000){
        answer(fd,false,"release the motion session and wait for fresh feedback");return;
    }
    bool expected=false;
    issued.store(now,std::memory_order_relaxed);
    previous_lock.store(state.locked,std::memory_order_relaxed);
    previous_reason.store(state.locked?(state.reason>0?state.reason:7):0,std::memory_order_relaxed);
    if(!requested.compare_exchange_strong(expected,true,std::memory_order_release)){
        answer(fd,false,"disable request already consumed");return;
    }
    // Blocks new sessions. Actual stop/disable confirmation belongs to RT.
    speed_jog_stop_request();
    while(axis_clock_us()-now<13000000){
        const auto current=power::Phase(phase.load(std::memory_order_acquire));
        if(current==power::Phase::Confirmed){
            answer(fd,true);acknowledged.store(true,std::memory_order_release);return;
        }
        if(current==power::Phase::Failed){answer(fd,false,"disable not confirmed; controller remains running");return;}
        poll(nullptr,0,2);
    }
    answer(fd,false,"disable receipt timeout; do not retry automatically");
}
}

bool speed_power_active(){return requested.load(std::memory_order_acquire);}
int speed_power_phase(){return phase.load(std::memory_order_acquire);}
int speed_power_issue(){return issue.load(std::memory_order_acquire);}
bool speed_power_previous_lock(){return previous_lock.load(std::memory_order_acquire);}
int speed_power_previous_reason(){return previous_reason.load(std::memory_order_acquire);}
void speed_power_status_persisted(bool clean){
    if(clean&&power::Phase(phase.load(std::memory_order_acquire))==power::Phase::Confirmed)
        final_state_persisted.store(true,std::memory_order_release);
}
power::Step speed_power_tick(std::uint64_t sample,std::uint64_t now,bool complete,bool session,
    const std::int32_t *actual,const std::int32_t *target,const std::uint16_t *states){
    if(!speed_power_active())return {};
    sequence.start(issued.load(std::memory_order_relaxed));
    const auto result=sequence.tick(sample,now,complete,session,actual,target,states);
    issue.store(int(sequence.issue()),std::memory_order_relaxed);
    if(sequence.phase()==power::Phase::Confirmed&&!confirmed_at.load(std::memory_order_relaxed))
        confirmed_at.store(now,std::memory_order_release);
    phase.store(int(sequence.phase()),std::memory_order_release);
    return result;
}
void speed_power_failed_send(){
    if(!speed_power_active())return;
    sequence.fail(power::Issue::Transmission);
    issue.store(int(sequence.issue()),std::memory_order_relaxed);
    phase.store(int(sequence.phase()),std::memory_order_release);
}
bool speed_power_exit_ready(std::uint64_t now){
    const auto at=confirmed_at.load(std::memory_order_acquire);
    // Allow the 50 ms status writer to publish the inactive/locked final state.
    return final_state_persisted.load(std::memory_order_acquire)&&
        power::Phase(phase.load(std::memory_order_acquire))==power::Phase::Confirmed&&at&&now>=at&&now-at>=100000&&
        (acknowledged.load(std::memory_order_acquire)||now-at>=300000);
}
int speed_power_prepare(std::uint32_t uid){
    struct stat dir{};
    if(geteuid()||!uid||uid==UINT32_MAX||lstat("/run/axis-jog",&dir)||
       !S_ISDIR(dir.st_mode)||dir.st_uid||(dir.st_mode&0022))return -1;
    const int fd=socket(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC|SOCK_NONBLOCK,0);
    if(fd<0)return -1;
    sockaddr_un addr{};addr.sun_family=AF_UNIX;std::strcpy(addr.sun_path,endpoint);
    if(bind(fd,reinterpret_cast<sockaddr*>(&addr),sizeof addr)) {close(fd);return -1;}
    if(chown(endpoint,0,dir.st_gid)||chmod(endpoint,0660)||listen(fd,2)){
        close(fd);unlink(endpoint);return -1;
    }
    return fd;
}
void speed_power_run(int listener,std::uint32_t uid){
    for(;;){
        pollfd event{listener,POLLIN,0};
        const int result=poll(&event,1,500);
        if(result<0&&errno==EINTR)continue;
        if(result<0||event.revents&(POLLERR|POLLHUP|POLLNVAL))break;
        if(!(event.revents&POLLIN))continue;
        const int fd=accept4(listener,nullptr,nullptr,SOCK_CLOEXEC|SOCK_NONBLOCK);
        if(fd<0)continue;
        ucred peer{};socklen_t n=sizeof peer;
        if(!getsockopt(fd,SOL_SOCKET,SO_PEERCRED,&peer,&n)&&(peer.uid==0||peer.uid==uid))serve(fd);
        close(fd);
    }
    close(listener);
}
