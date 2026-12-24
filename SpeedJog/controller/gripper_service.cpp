#include "gripper_service.hpp"
#include "speed_jog.hpp"
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

namespace {
#ifndef SPEED_JOG_TESTING
enum class Result:int {Pending=0,Committed=1,Success=2,Busy=3,NotReady=4,Expired=5,
    Cancelled=6,SendFailed=7,InvalidMapping=8,InvalidRequest=9,Unknown=10};
#else
using Result=SpeedGripperResult;
std::atomic<std::uint64_t> test_now{0};
void (*before_commit)()=nullptr;
void (*after_permission)()=nullptr;
#endif
constexpr const char *endpoint="/run/axis-jog/gripper.sock";
constexpr std::uint64_t id_mask=(std::uint64_t(1)<<47)-1;
std::atomic<std::uint64_t> mailbox{std::uint64_t(Result::Unknown)},next_id{1};
std::atomic<std::uint64_t> issued{0},deadline{0};
std::atomic<std::uint32_t> mapping_bits{0};
std::atomic_flag producer=ATOMIC_FLAG_INIT;
static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
std::uint64_t clock_us(){
#ifdef SPEED_JOG_TESTING
    if(const auto now=test_now.load(std::memory_order_relaxed))return now;
#endif
    timespec t{};if(clock_gettime(CLOCK_MONOTONIC,&t))return 0;
    return std::uint64_t(t.tv_sec)*1000000+std::uint64_t(t.tv_nsec)/1000;
}
Result result(std::uint64_t word){return Result(word&255);}
std::uint64_t identifier(std::uint64_t word){return word>>17;}
bool closing(std::uint64_t word){return (word&(std::uint64_t(1)<<16))!=0;}
bool inflight(std::uint64_t word){return identifier(word)&&(result(word)==Result::Pending||result(word)==Result::Committed);}
bool valid_mapping(SpeedGripperMapping m){
    return m.mask&&!(m.open_value&~m.mask)&&!(m.close_value&~m.mask)&&m.open_value!=m.close_value;
}
std::uint32_t pack_mapping(SpeedGripperMapping m){
    return valid_mapping(m)?std::uint32_t(m.mask)|(std::uint32_t(m.open_value)<<8)|(std::uint32_t(m.close_value)<<16):0;
}
std::uint64_t request(bool close,std::uint64_t now,std::uint64_t until){
    if(producer.test_and_set(std::memory_order_acquire))return 0;
    const auto old=mailbox.load(std::memory_order_acquire);
    if(inflight(old)){producer.clear(std::memory_order_release);return 0;}
    auto id=next_id.fetch_add(1)&id_mask;if(!id)id=next_id.fetch_add(1)&id_mask;
    const Result code=!mapping_bits.load()?Result::InvalidMapping:
        (!now||until<=now||until-now>300000)?Result::InvalidRequest:Result::Pending;
    issued.store(now,std::memory_order_relaxed);deadline.store(until,std::memory_order_relaxed);
    mailbox.store((id<<17)|(std::uint64_t(close)<<16)|std::uint64_t(code),std::memory_order_release);
    producer.clear(std::memory_order_release);return id;
}
Result query(std::uint64_t id,std::uint64_t *word=nullptr){
    if(!id)return Result::Busy;
    const auto value=mailbox.load(std::memory_order_acquire);
    if(identifier(value)!=id)return Result::Unknown;
    if(word)*word=value;
    return result(value);
}
bool cancel(std::uint64_t id){
    auto value=mailbox.load(std::memory_order_acquire);
    while(id&&identifier(value)==id&&result(value)==Result::Pending){
        const auto after=(value&~std::uint64_t(255))|std::uint64_t(Result::Cancelled);
        if(mailbox.compare_exchange_weak(value,after,std::memory_order_acq_rel))return true;
    }
    return false;
}
const char *error_text(Result code){
    switch(code){
    case Result::Busy:return "夹爪请求正在处理";
    case Result::NotReady:return "机械臂未停稳、正在运动或驱动状态不允许夹爪操作";
    case Result::Expired:return "夹爪请求超时，未延后执行";
    case Result::Cancelled:return "夹爪请求已取消";
    case Result::SendFailed:return "夹爪输出已写入，发送结果未确认";
    case Result::InvalidMapping:return "夹爪输出映射未配置";
    case Result::InvalidRequest:return "无效夹爪请求";
    case Result::Committed:return "夹爪命令已提交，但发送结果尚未确认";
    default:return "夹爪操作未确认，请检查控制器状态";
    }
}
void reply(int fd,Result code,std::uint64_t word=0){
    char message[512];
    const int size=code==Result::Success?
        std::snprintf(message,sizeof message,"{\"ok\":true,\"command\":\"%s\",\"output\":%u}",closing(word)?"close":"open",unsigned((word>>8)&255)):
        std::snprintf(message,sizeof message,"{\"ok\":false,\"error\":\"%s\"}",error_text(code));
    if(size>0&&size<int(sizeof message))send(fd,message,std::size_t(size),MSG_NOSIGNAL|MSG_DONTWAIT);
}
void serve(int fd){
    pollfd p{fd,POLLIN,0};
    if(poll(&p,1,500)<=0||!(p.revents&POLLIN)||(p.revents&(POLLHUP|POLLERR|POLLNVAL)))return;
    char command[8]{};const auto n=recv(fd,command,sizeof command,MSG_DONTWAIT|MSG_TRUNC);
    const bool open=n==5&&!std::memcmp(command,"OPEN\n",5);
    const bool close=n==6&&!std::memcmp(command,"CLOSE\n",6);
    if(!open&&!close){reply(fd,Result::InvalidRequest);return;}
    p.revents=0;
    if(poll(&p,1,0)<0||(p.revents&(POLLHUP|POLLERR|POLLNVAL|POLLIN)))return;
    const auto now=clock_us(),until=now+300000;
    const auto id=request(close,now,until);
    if(!id){reply(fd,Result::Busy);return;}
    Result code=Result::Pending;std::uint64_t word=0;bool connected=true;
    for(;;){
        code=query(id,&word);
        if(code!=Result::Pending&&code!=Result::Committed)break;
        p.revents=0;const int activity=poll(&p,1,1);
        if(activity<0&&errno!=EINTR)connected=false;
        if(activity>0&&(p.revents&(POLLHUP|POLLERR|POLLNVAL|POLLIN)))connected=false;
        const bool expired=clock_us()>=until;
        if(!connected||expired){
            if(cancel(id)){code=expired?Result::Expired:Result::Cancelled;break;}
            code=query(id,&word);
            // A committed write is not relabelled as cancelled, retried, or
            // acknowledged without finish(). Keep the mailbox busy until RT
            // finishes, but do not block this network worker indefinitely.
            if(code==Result::Committed||code!=Result::Pending)break;
        }
    }
    if(connected)reply(fd,code,word);
}
}

bool speed_gripper_begin(std::uint8_t current,std::uint64_t sampled_us,
                         std::uint8_t *output,std::uint64_t *id){
    if(!output||!id)return false;
    auto value=mailbox.load(std::memory_order_acquire);
    if(!identifier(value)||result(value)!=Result::Pending)return false;
    const auto map=mapping_bits.load(std::memory_order_acquire);
    const auto until=deadline.load(std::memory_order_acquire),created=issued.load(std::memory_order_acquire);
    const auto mask=std::uint8_t(map),bits=std::uint8_t(map>>(closing(value)?16:8));
    const auto next=std::uint8_t((current&std::uint8_t(~mask))|(bits&mask));
#ifdef SPEED_JOG_TESTING
    if(before_commit)before_commit();
#endif
    const bool permitted=speed_jog_gripper_permitted(sampled_us);
#ifdef SPEED_JOG_TESTING
    if(after_permission)after_permission();
#endif
    const auto now=clock_us();
    const Result code=!map?Result::InvalidMapping:now>=until?Result::Expired:
        (!now||now<created||now<sampled_us||now-sampled_us>3000||!permitted)?
        Result::NotReady:Result::Committed;
    const auto after=(value&~std::uint64_t(65535))|(std::uint64_t(next)<<8)|std::uint64_t(code);
    const auto request_id=identifier(value);
    if(!mailbox.compare_exchange_strong(value,after,std::memory_order_acq_rel)||code!=Result::Committed)return false;
    *output=next;*id=request_id;return true;
}
void speed_gripper_finish(std::uint64_t id,bool send_ok){
    auto value=mailbox.load(std::memory_order_acquire);
    if(identifier(value)!=id||result(value)!=Result::Committed)return;
    const auto after=(value&~std::uint64_t(255))|std::uint64_t(send_ok?Result::Success:Result::SendFailed);
    mailbox.compare_exchange_strong(value,after,std::memory_order_release);
}
int speed_gripper_prepare_server(std::uint32_t uid,SpeedGripperMapping mapping){
    struct stat dir{};
    if(!valid_mapping(mapping)||geteuid()!=0||!uid||uid==UINT32_MAX||lstat("/run/axis-jog",&dir)||
       !S_ISDIR(dir.st_mode)||dir.st_uid||(dir.st_mode&0022))return -1;
    const int fd=socket(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC|SOCK_NONBLOCK,0);if(fd<0)return -1;
    sockaddr_un address{};address.sun_family=AF_UNIX;std::strcpy(address.sun_path,endpoint);
    if(bind(fd,reinterpret_cast<sockaddr*>(&address),sizeof address)){close(fd);return -1;}
    if(chown(endpoint,0,dir.st_gid)||chmod(endpoint,0660)||listen(fd,2)){close(fd);unlink(endpoint);return -1;}
    mapping_bits.store(pack_mapping(mapping),std::memory_order_release);return fd;
}
int speed_gripper_run_server(int listener,std::uint32_t uid){
    if(listener<0||!uid||uid==UINT32_MAX){if(listener>=0)close(listener);return -1;}
    for(;;){
        pollfd p{listener,POLLIN,0};const int event=poll(&p,1,1000);
        if(event<0&&errno==EINTR)continue;
        if(event<0||(p.revents&(POLLERR|POLLNVAL|POLLHUP)))break;
        if(!(p.revents&POLLIN))continue;
        const int fd=accept4(listener,nullptr,nullptr,SOCK_CLOEXEC|SOCK_NONBLOCK);if(fd<0)continue;
        ucred peer{};socklen_t length=sizeof peer;
        if(getsockopt(fd,SOL_SOCKET,SO_PEERCRED,&peer,&length)==0&&peer.uid==uid)serve(fd);
        close(fd);
    }
    close(listener);return -1;
}

#ifdef SPEED_JOG_TESTING
void speed_gripper_test_reset(SpeedGripperMapping mapping){
    if(inflight(mailbox.load()))__builtin_trap();
    mailbox.store(std::uint64_t(Result::Unknown));mapping_bits.store(pack_mapping(mapping));
    test_now.store(0);before_commit=nullptr;after_permission=nullptr;
}
void speed_gripper_test_set_monotonic_us(std::uint64_t now){test_now.store(now);}
std::uint64_t speed_gripper_test_request(bool close,std::uint64_t now,std::uint64_t until){return request(close,now,until);}
SpeedGripperResult speed_gripper_test_result(std::uint64_t id){return query(id);}
bool speed_gripper_test_cancel(std::uint64_t id){return cancel(id);}
void speed_gripper_test_serve(int fd){serve(fd);}
void speed_gripper_test_before_commit(void (*hook)()){before_commit=hook;}
void speed_gripper_test_after_permission(void (*hook)()){after_permission=hook;}
#endif
