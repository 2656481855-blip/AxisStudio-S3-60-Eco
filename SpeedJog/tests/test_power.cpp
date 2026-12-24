#include "../controller/power_service.hpp"
#include <cassert>
#include <cstdio>

struct Rig {
    power::Sequence s;
    std::int32_t q[6]{100,200,300,400,500,600},target[6]{100,200,300,400,500,600};
    std::uint16_t sw[6]{0x237,0x237,0x237,0x237,0x237,0x237};
    std::uint64_t t=1000000;
    Rig(){s.start(t);}
    power::Step next(bool complete=true,bool session=false,std::uint64_t age=20){t+=1000;return s.tick(t,t+age,complete,session,q,target,sw);}
    void state(std::uint16_t word){for(auto &v:sw)v=word;}
    void until(power::Phase p){for(int n=0;n<4000&&s.phase()!=p&&s.phase()!=power::Phase::Failed;++n)next();assert(s.phase()==p);}
};
int main(){
    {Rig r;int commands=0;
     for(int n=0;n<2000&&r.s.phase()!=power::Phase::Confirmed;++n){
        const auto step=r.next();if(!step.write)continue;
        ++commands;
        if(commands==1){assert(step.word==7);r.state(0x233);}
        if(commands==2){assert(step.word==6);r.state(0x231);}
        if(commands==3){assert(step.word==0);r.state(0x250);}
     }
     assert(commands==3&&r.s.phase()==power::Phase::Confirmed);
     r.next();assert(r.s.phase()==power::Phase::Confirmed);
     r.state(0x237);r.next();assert(r.s.phase()==power::Phase::Failed);}
    for(unsigned axis=0;axis<6;++axis){
        {Rig r;r.target[axis]+=10;r.next();assert(r.s.issue()==power::Issue::Moving);}
        {Rig r;r.target[axis]+=8;r.until(power::Phase::DisableOperation);}
        {Rig r;r.sw[axis]=8;r.next();assert(r.s.issue()==power::Issue::Drive);}
        {Rig r;r.until(power::Phase::DisableOperation);r.q[axis]+=20;r.state(0x233);r.next();
         assert(r.s.phase()==power::Phase::DisableOperation);r.until(power::Phase::Shutdown);}
        {Rig r;r.until(power::Phase::DisableOperation);r.state(0x233);r.sw[axis]=0x237;
         for(int n=0;n<3001;++n){r.next();}
         assert(r.s.issue()==power::Issue::Timeout);}
    }
    {Rig r;r.next(false);assert(r.s.issue()==power::Issue::Feedback);}
    {Rig r;r.state(0x250);r.target[0]+=100000;r.until(power::Phase::Confirmed);}
    {Rig r;r.next(true,true);assert(r.s.issue()==power::Issue::Session);}
    {Rig r;r.next(true,false,3001);assert(r.s.issue()==power::Issue::Feedback);}
    {Rig r;r.next();r.t+=3001;r.next();assert(r.s.issue()==power::Issue::Feedback);}
    {Rig r;r.s.fail(power::Issue::Transmission);for(int n=0;n<100;++n)assert(!r.next().write);assert(r.s.phase()==power::Phase::Failed);}
    std::puts("PASS power: confirmed 7->6->0, six-axis disabled dwell, no target writes, session/motion/stale/partial/fault rejection, no late retry");
}
