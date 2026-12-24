// Offline only: synthetic drive samples and anonymous Unix socket pairs.
#include "../controller/gripper_service.hpp"
#include "../controller/speed_jog.hpp"
#include "../../AxisJog/roscomm.hpp"
#include <algorithm>
#include <array>
#include <cassert>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace {
using Result=SpeedGripperResult;
struct Wire {std::uint64_t t,press;std::int32_t state,reason,ready,valid;double q[6],xyz[3];};
struct Rig {
    std::int32_t actual[6]{},target[6]{},next[6]{};
    std::uint16_t states[6]{0x27,0x27,0x27,0x27,0x27,0x27};
    std::int8_t modes[6]{8,8,8,8,8,8},displays[6]{8,8,8,8,8,8};
    std::uint64_t now=1000000;
    bool communication=true,initialized=true;
    int peer=-1;Wire wire{};
    Rig(){
        speed_jog_test_reset();speed_gripper_test_reset({1,0,1});
        assert(jog::as_counts(Eigen::Map<const jog::Q>(spec::home),actual));
        std::copy_n(actual,6,target);
    }
    ~Rig(){
        speed_gripper_test_before_commit(nullptr);
        speed_gripper_test_after_permission(nullptr);
        speed_jog_stop_request();tick();speed_jog_test_io();
        assert(!speed_jog_test_busy());if(peer>=0)close(peer);
        speed_jog_test_reset();speed_gripper_test_reset({1,0,1});
    }
    void clocks(std::uint64_t t){speed_jog_test_set_monotonic_us(t);speed_gripper_test_set_monotonic_us(t);}
    void tick(){
        now+=1000;clocks(now);
        Eigen::internal::set_is_malloc_allowed(false);
        const bool write=speed_jog_tick(actual,target,states,modes,displays,communication,initialized,now,next);
        Eigen::internal::set_is_malloc_allowed(true);
        if(write)std::copy_n(next,6,target);
        std::copy_n(target,6,actual);
        speed_jog_test_io();
        if(peer>=0){Wire w{};while(recv(peer,&w,sizeof w,MSG_DONTWAIT)==ssize_t(sizeof w))wire=w;}
    }
    void run(int n){while(n--)tick();}
    void ready(){run(120);assert(speed_jog_gripper_permitted(now));}
    std::uint64_t request(bool close=true,std::uint64_t lifetime=300000){return speed_gripper_test_request(close,now,now+lifetime);}
    bool begin(std::uint8_t current,std::uint8_t& output,std::uint64_t& id){
        Eigen::internal::set_is_malloc_allowed(false);
        const bool ok=speed_gripper_begin(current,now,&output,&id);
        Eigen::internal::set_is_malloc_allowed(true);return ok;
    }
    void connect(){
        int fd[2];assert(socketpair(AF_UNIX,SOCK_SEQPACKET,0,fd)==0);
        assert(speed_jog_test_attach(fd[0]));peer=fd[1];run(25);assert(wire.ready);
    }
    void jog(jog::Action action){
        jog::JogFrame f{{60,jog::command_type,ROS_COM_TYPE_SRV_REQ,0},1,1,wire.t,int(action),0,0,1,10,0};
        assert(send(peer,&f,sizeof f,MSG_NOSIGNAL)==ssize_t(sizeof f));speed_jog_test_io();
    }
};
std::uint64_t cancel_id=0,late_clock=0;
void cancel_hook(){speed_gripper_test_before_commit(nullptr);assert(speed_gripper_test_cancel(cancel_id));}
void lock_hook(){speed_gripper_test_before_commit(nullptr);speed_jog_stop_request();}
void late_hook(){
    speed_gripper_test_before_commit(nullptr);
    speed_gripper_test_after_permission(nullptr);
    speed_gripper_test_set_monotonic_us(late_clock);speed_jog_test_set_monotonic_us(late_clock);
}
std::string response(int fd){char text[512]{};const auto n=recv(fd,text,sizeof text,0);assert(n>0);return {text,std::size_t(n)};}
}

int main(){
    assert(speed_gripper_prepare_server(0,{1,0,1})<0);
    assert(speed_gripper_prepare_server(1000,{0,0,0})<0);
    {
        Rig r;std::uint8_t output=0x55;std::uint64_t id=99;
        assert(!r.begin(0xa0,output,id)&&output==0x55&&id==99); // no startup output
        const auto pending=r.request();r.tick();assert(!r.begin(0xa0,output,id));
        assert(speed_gripper_test_result(pending)==Result::NotReady);
        r.ready();assert(!r.begin(0xa0,output,id)); // readiness cannot replay a refusal
        for(int current=0;current<256;++current)for(bool close:{false,true}){
            const auto request=r.request(close);r.tick();
            assert(r.begin(std::uint8_t(current),output,id)&&id==request);
            assert(output==std::uint8_t((current&~1)|int(close)));
            assert((output&0xfe)==(current&0xfe)); // all seven unrelated bits preserved
            assert(speed_gripper_test_result(id)==Result::Committed);
            assert(!r.begin(std::uint8_t(current),output,id)); // no duplicate write
            assert(!r.request()); // still busy until the actual bus send completes
            assert(!speed_gripper_test_cancel(id));
            speed_gripper_finish(id,true);assert(speed_gripper_test_result(id)==Result::Success);
            assert(!r.begin(std::uint8_t(current),output,id));
        }
    }
    for(int scenario=0;scenario<7;++scenario){
        Rig r;r.ready();std::uint8_t output=0x55;std::uint64_t id=99;
        const auto request=r.request(true,scenario==1?2000:300000);
        if(scenario==0)assert(speed_gripper_test_cancel(request));
        if(scenario==1)r.clocks(r.now+3000);
        if(scenario==2){r.communication=false;r.tick();}
        if(scenario==3)speed_jog_stop_request();
        if(scenario==4)r.clocks(r.now+4000);
        if(scenario==5){cancel_id=request;speed_gripper_test_before_commit(cancel_hook);}
        if(scenario==6)speed_gripper_test_before_commit(lock_hook);
        assert(!r.begin(0xa0,output,id)&&output==0x55&&id==99);
        const Result expected[]={Result::Cancelled,Result::Expired,Result::NotReady,Result::NotReady,
                                 Result::NotReady,Result::Cancelled,Result::NotReady};
        assert(speed_gripper_test_result(request)==expected[scenario]);
        r.communication=true;r.run(130);assert(!r.begin(0xa0,output,id));
    }
    {
        Rig r;r.ready();const auto request=r.request(true,2000);
        late_clock=r.now+2500;speed_gripper_test_after_permission(late_hook);
        std::uint8_t output=0;std::uint64_t id=0;
        assert(!r.begin(0xa0,output,id)&&speed_gripper_test_result(request)==Result::Expired);
    }
    {
        Rig r;r.ready();r.connect();assert(speed_jog_gripper_permitted(r.now));
        const auto request=r.request();r.jog(jog::Action::Start);r.tick();
        std::uint8_t output=0;std::uint64_t id=0;
        assert(!r.begin(0xa0,output,id)&&speed_gripper_test_result(request)==Result::NotReady);
        r.run(50);assert(!speed_jog_gripper_permitted(r.now));
        r.jog(jog::Action::Stop);r.tick();
        while(speed_jog_test_state()==int(jog::State::Braking)||speed_jog_test_state()==int(jog::State::Settling)){
            assert(!speed_jog_gripper_permitted(r.now));r.tick();
        }
        r.run(120);assert(speed_jog_gripper_permitted(r.now)); // Idle connection allowed
    }
    {
        Rig r;r.ready();r.connect();
        // A real protocol fault can retire the session without setting the
        // process lock. Retiring a fault must not turn into an I/O permission.
        r.jog(jog::Action::Continue);r.tick();
        assert(speed_jog_test_state()==int(jog::State::Fault));
        assert(speed_jog_test_reason()==int(jog::Reason::Protocol));
        assert(!speed_jog_test_locked()&&!speed_jog_test_busy());
        assert(!speed_jog_gripper_permitted(r.now));
        const auto request=r.request();r.tick();
        std::uint8_t output=0;std::uint64_t id=0;
        assert(!r.begin(0xa0,output,id)&&speed_gripper_test_result(request)==Result::NotReady);
    }
    {
        Rig r;r.ready();const auto request=r.request();r.tick();
        std::uint8_t latched=0xa0,output=0;std::uint64_t id=0;
        assert(r.begin(latched,output,id)&&id==request);latched=output;
        speed_gripper_finish(id,false);speed_jog_stop_request();
        assert(speed_gripper_test_result(id)==Result::SendFailed&&latched==0xa1);
        assert(!r.begin(latched,output,id)&&latched==0xa1); // no automatic reversal/retry
    }
    for(bool close:{false,true}){
        Rig r;r.ready();int fd[2];assert(socketpair(AF_UNIX,SOCK_SEQPACKET,0,fd)==0);
        const char *command=close?"CLOSE\n":"OPEN\n";
        assert(send(fd[1],command,std::strlen(command),0)>0);
        std::thread server([&]{speed_gripper_test_serve(fd[0]);::close(fd[0]);});
        std::uint8_t output=0;std::uint64_t id=0;bool committed=false;
        for(int i=0;i<200&&!committed;++i){r.tick();committed=r.begin(0xab,output,id);if(!committed)std::this_thread::sleep_for(std::chrono::milliseconds(1));}
        assert(committed);pollfd p{fd[1],POLLIN,0};assert(poll(&p,1,5)==0); // ACK waits for send completion
        speed_gripper_finish(id,true);
        const auto text=response(fd[1]);assert(text.find("\"ok\":true")!=std::string::npos);
        assert(text.find(close?"\"command\":\"close\"":"\"command\":\"open\"")!=std::string::npos);
        assert(text.find(close?"\"output\":171":"\"output\":170")!=std::string::npos);
        server.join();::close(fd[1]);
    }
    for(const auto& command:{std::string("open\n"),std::string("CLOSE\nextra"),std::string("OPEN\n\0",6)}){
        Rig r;r.ready();int fd[2];assert(socketpair(AF_UNIX,SOCK_SEQPACKET,0,fd)==0);
        assert(send(fd[1],command.data(),command.size(),0)>0);
        std::thread server([&]{speed_gripper_test_serve(fd[0]);close(fd[0]);});
        assert(response(fd[1]).find("\"ok\":false")!=std::string::npos);server.join();close(fd[1]);
        std::uint8_t output=0;std::uint64_t id=0;assert(!r.begin(0xa0,output,id));
    }
    for(bool sent:{false,true}){
        Rig r;r.ready();int fd[2];assert(socketpair(AF_UNIX,SOCK_SEQPACKET,0,fd)==0);
        if(sent)assert(send(fd[1],"OPEN\n",5,0)==5);
        close(fd[1]);speed_gripper_test_serve(fd[0]);close(fd[0]);
        std::uint8_t output=0;std::uint64_t id=0;assert(!r.begin(0xa0,output,id));
    }
    {
        Rig r;r.ready();speed_gripper_test_set_monotonic_us(0); // real bounded network timeout
        int fd[2];assert(socketpair(AF_UNIX,SOCK_SEQPACKET,0,fd)==0);assert(send(fd[1],"CLOSE\n",6,0)==6);
        std::thread server([&]{speed_gripper_test_serve(fd[0]);close(fd[0]);});
        assert(response(fd[1]).find("\"ok\":false")!=std::string::npos);server.join();close(fd[1]);
        r.tick();std::uint8_t output=0;std::uint64_t id=0;assert(!r.begin(0xa0,output,id));
    }
    puts("PASS gripper: bit0-only RMW, no startup/reconnect/timeout/closed-client write, stable idle permission, same-cycle jog/STOP priority, cancellation/expiry, single commit, ACK after send, ambiguous-send latch preserved");
}
