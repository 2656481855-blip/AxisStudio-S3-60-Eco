#include "reset_service.hpp"
#include "speed_jog.hpp"
#include "entry_support.hpp"
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace {
constexpr const char *endpoint="/run/axis-jog/reset.sock";
const char *error_text(SpeedJogResetResult result){
    switch(result){
    case SpeedJogResetResult::Busy:return "复位请求正在处理";
    case SpeedJogResetResult::NotLocked:return "控制器当前没有故障锁";
    case SpeedJogResetResult::SessionActive:return "请先断开点动会话";
    case SpeedJogResetResult::NotReady:return "驱动或通信尚未就绪";
    case SpeedJogResetResult::StaleFeedback:return "关节反馈不新鲜";
    case SpeedJogResetResult::Unstable:return "位置尚未稳定，请停稳后再解除";
    case SpeedJogResetResult::Following:return "目标与实测位置尚未收敛";
    case SpeedJogResetResult::Geometry:return "当前位置未通过模型检查";
    case SpeedJogResetResult::Expired:return "复位请求超时，未延后执行";
    case SpeedJogResetResult::Cancelled:return "复位请求已取消";
    default:return "复位请求未完成，请重新读取控制器状态";
    }
}
void reply(int fd,bool ok,const char *error){
    char text[512];
    const int n=ok?std::snprintf(text,sizeof text,"{\"ok\":true}"):
        std::snprintf(text,sizeof text,"{\"ok\":false,\"error\":\"%s\"}",error);
    if(n>0&&n<int(sizeof text))send(fd,text,size_t(n),MSG_NOSIGNAL);
}
void serve(int fd){
    pollfd p{fd,POLLIN,0};
    if(poll(&p,1,500)<=0||!(p.revents&POLLIN)||
       (p.revents&(POLLHUP|POLLERR|POLLNVAL)))return;
    char command[8]{};
    if(recv(fd,command,sizeof command,0)!=6||std::memcmp(command,"RESET\n",6)){
        reply(fd,false,"无效复位请求");return;
    }
    p.revents=0;
    if(poll(&p,1,0)<0||p.revents&(POLLHUP|POLLERR|POLLNVAL|POLLIN))return;
    const auto now=axis_clock_us(),deadline=now+300000;
    const auto id=speed_jog_request_reset(now,deadline);
    if(!id){reply(fd,false,error_text(SpeedJogResetResult::Busy));return;}
    bool connected=true;
    SpeedJogResetResult result=SpeedJogResetResult::Pending;
    for(;;){
        result=speed_jog_reset_result(id);
        if(result!=SpeedJogResetResult::Pending)break;
        p.revents=0;
        const int activity=poll(&p,1,1);
        if(activity>0&&(p.revents&(POLLHUP|POLLERR|POLLNVAL|POLLIN)))connected=false;
        if(!connected||axis_clock_us()>deadline){
            if(speed_jog_cancel_reset(id)){
                result=SpeedJogResetResult::Cancelled;break;
            }
            // A reset already committed by RT is reported by its actual result,
            // never relabelled as cancelled and never submitted a second time.
        }
    }
    std::fprintf(stderr,"software_reset id=%llu result=%d\n",(unsigned long long)id,int(result));
    if(connected)reply(fd,result==SpeedJogResetResult::Success,error_text(result));
}
}

int speed_reset_prepare(std::uint32_t uid){
    struct stat dir{};
    if(geteuid()!=0||uid==0||uid==UINT32_MAX||lstat("/run/axis-jog",&dir)||
       !S_ISDIR(dir.st_mode)||dir.st_uid||(dir.st_mode&0022))return -1;
    const int fd=socket(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC|SOCK_NONBLOCK,0);
    if(fd<0)return -1;
    sockaddr_un address{};address.sun_family=AF_UNIX;
    std::strcpy(address.sun_path,endpoint);
    if(bind(fd,reinterpret_cast<sockaddr*>(&address),sizeof address)){
        close(fd);return -1;
    }
    if(chown(endpoint,0,dir.st_gid)||chmod(endpoint,0660)||listen(fd,2)){
        close(fd);unlink(endpoint);return -1;
    }
    return fd;
}

void speed_reset_run(int listener,std::uint32_t uid){
    for(;;){
        pollfd p{listener,POLLIN,0};
        const int event=poll(&p,1,1000);
        if(event<0&&errno==EINTR)continue;
        if(event<0||(p.revents&(POLLERR|POLLNVAL|POLLHUP)))break;
        if(!(p.revents&POLLIN))continue;
        const int fd=accept4(listener,nullptr,nullptr,SOCK_CLOEXEC|SOCK_NONBLOCK);
        if(fd<0)continue;
        ucred peer{};socklen_t length=sizeof peer;
        if(getsockopt(fd,SOL_SOCKET,SO_PEERCRED,&peer,&length)==0&&peer.uid==uid)serve(fd);
        close(fd);
    }
    close(listener);
}
