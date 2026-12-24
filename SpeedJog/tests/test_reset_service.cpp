// Offline Unix socket-pair protocol test. No EtherCAT or real reset state.
#include "../controller/reset_service.cpp"
#include <atomic>
#include <cassert>
#include <chrono>
#include <string>
#include <thread>
namespace {
std::atomic<int> submitted{0};
std::atomic<bool> timeout_case{false},cancelled{false};
}
extern "C" uint64_t axis_clock_us(){
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
std::uint64_t speed_jog_request_reset(std::uint64_t now,std::uint64_t deadline){
    assert(deadline>now);++submitted;return 1;
}
SpeedJogResetResult speed_jog_reset_result(std::uint64_t id){
    assert(id==1);
    if(cancelled)return SpeedJogResetResult::Cancelled;
    return timeout_case?SpeedJogResetResult::Pending:SpeedJogResetResult::Success;
}
bool speed_jog_cancel_reset(std::uint64_t id){assert(id==1);cancelled=true;return true;}
int main(){
    for(int scenario=0;scenario<4;++scenario){
        submitted=0;cancelled=false;timeout_case=scenario==3;
        int fd[2];assert(socketpair(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC,0,fd)==0);
        const char *command=scenario==1?"MOVE\n":"RESET\n";
        assert(send(fd[1],command,std::strlen(command),0)>0);
        if(scenario==2){close(fd[1]);serve(fd[0]);assert(submitted==0);}
        else{
            std::thread worker([&]{serve(fd[0]);});
            char response[512]{};
            const auto n=recv(fd[1],response,sizeof response,0);assert(n>0);
            const std::string text(response,n);
            assert(text.find(scenario==0?"\"ok\":true":"\"ok\":false")!=std::string::npos);
            worker.join();close(fd[1]);
            assert(submitted==(scenario==1?0:1));
            if(scenario==3)assert(cancelled);
        }
        close(fd[0]);
    }
    puts("PASS reset protocol: one request, invalid frame, closed client, timeout cancellation");
}
