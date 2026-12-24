// Exercise the actual planner stdout format, microsecond rounding, field
// program validation and 1 kHz motion core without a driver or socket endpoint.
#define main planner_command_main
#include "../tools/program_planner.cpp"
#undef main
#include "../../AxisJog/program.hpp"
#include <cassert>
#include <memory>
#include <sstream>

namespace {
void put_q(std::ostream& out,const Q& q){for(int j=0;j<6;++j)out<<' '<<q(j);out<<'\n';}
void pipeline(int kind){
    const Q home=Eigen::Map<const Q>(spec::home);
    Q goal=home;goal(0)+=.05;
    std::ostringstream input;input<<std::setprecision(17);
    input<<(kind==3?3:1)<<'\n';put_q(input,home);
    if(kind==0||kind==3){input<<"0 10";put_q(input,goal);}
    if(kind==1||kind==3){
        if(kind==3)goal(1)+=.02;
        input<<"1 20";put_q(input,goal);
    }
    if(kind==2||kind==3){
        const Q start=kind==2?home:goal;
        const Pose base=tcp(start);Pose via=base,end=base;
        via.p+=P(.002,.003,0);end.p+=P(.006,0,0);
        const Q middle=inverse(via,start),finish=inverse(end,middle);
        input<<"2 20";put_q(input,finish);put_q(input,middle);
    }
    std::istringstream in(input.str());std::ostringstream emitted;
    auto *oldin=std::cin.rdbuf(in.rdbuf());auto *oldout=std::cout.rdbuf(emitted.rdbuf());
    all.clear();const int code=planner_command_main();
    std::cin.rdbuf(oldin);std::cout.rdbuf(oldout);std::cin.clear();std::cout.clear();
    assert(code==0);
    std::istringstream planned(emitted.str());unsigned count;assert(planned>>count);
    auto program=std::make_unique<jog::Program>(99,count);
    for(unsigned i=0;i<count;++i){
        jog::ProgramNode n;P position;int block;
        assert(planned>>n.t);
        for(int j=0;j<6;++j)assert(planned>>n.q(j));
        for(int j=0;j<6;++j)assert(planned>>n.v(j));
        for(int j=0;j<3;++j)assert(planned>>position(j));
        assert(planned>>block);
        assert((position-tcp(n.q).p).norm()<1e-12);
        if(!program->append(n)){
            std::cerr<<"Rejected rounded planner node "<<i<<" type "<<kind<<'\n';assert(false);
        }
    }
    assert(program->finish());
    jog::Controller controller;jog::Input sample;
    sample.now=1000000;sample.measured=sample.previous_target=home;
    sample.feedback_valid=sample.target_valid=sample.manual_permit=sample.drive_ready=true;
    auto tick=[&](const jog::Command& cmd){
        const auto before=controller.status();sample.sampled=sample.now+=1000;
        auto out=controller.tick(sample,cmd);assert(out.target_valid);
        assert(peak(out.velocity-before.velocity)<=jog::accel*.001+1e-9);
        assert(peak(out.velocity)<=10.*jog::joint_rate+1e-9);
        int32_t counts[6];assert(as_counts(out.target,counts));
        sample.measured=sample.previous_target=measured_radians(counts);
        return out;
    };
    for(int i=0;i<25;++i)tick({});
    jog::Command command{jog::Action::Start,jog::Frame::Program,0,0,10,1,1,sample.now+1000,0};
    command.program_id=99;command.program=program.get();
    auto out=tick(command);
    for(unsigned i=0;i<90000&&out.state!=jog::State::Idle;++i){
        if(i%40==0&&out.state==jog::State::Moving){
            command.action=jog::Action::Continue;++command.sequence;command.issued=sample.now+1000;
            out=tick(command);
        }else out=tick({});
    }
    assert(out.state==jog::State::Idle&&peak(out.target-program->goal())<1e-12);
    std::cout<<"PASS native planner -> rounded wire nodes -> Program -> 1kHz core, type "
             <<kind<<", nodes="<<count<<", seconds="<<program->duration()<<'\n';
}
}
int main(){std::ios::sync_with_stdio(false);for(int kind=0;kind<4;++kind)pipeline(kind);}
