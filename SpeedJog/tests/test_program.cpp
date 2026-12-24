// No controller, network, EtherCAT or power service. Synthetic servo + socketpair.
#include "../../AxisJog/program.hpp"
#include "../../AxisJog/roscomm.hpp"
#include "../../AxisJog/field.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <memory>
#include <sys/socket.h>
#include <unistd.h>
using namespace jog;
namespace {
using jog::Action;
constexpr Time id=0x12345678abcdef;
double peak(const Q& q){return q.cwiseAbs().maxCoeff();}
Q home(){return Eigen::Map<const Q>(spec::home);}
ProgramNode node(unsigned i){
    ProgramNode n;n.t=20000*i;
    const double u=double(i)/150;
    n.q=home();n.q(0)+=.09*(3*u*u-2*u*u*u);
    n.v(0)=.09*(6*u-6*u*u)/3;
    return n;
}
std::unique_ptr<Program> make_program(){
    auto p=std::make_unique<Program>(id,151);
    for(unsigned i=0;i<=150;++i)assert(p->append(node(i)));
    assert(p->finish());return p;
}
JogFrame request(Time token,Time seq,Time echo){
    return {{60,program_type,2,0},token,seq,echo,
            int32_t(uint32_t(id)),int32_t(uint32_t(id>>32)),0,0,0,0};
}
void validation(){
    auto p=make_program();
    assert(p->ready()&&p->size()==151&&p->duration()==3.);
    Q q,v;assert(!p->sample(1.5,q,v));
    assert(std::abs(q(0)-home()(0)-.045)<1e-12&&std::abs(v(0)-.045)<1e-12);
    assert(p->sample(4.,q,v)&&v.isZero(0.)&&peak(q-p->goal())==0.);
    auto a=node(0),b=node(1);
    b.t=50001;assert(!Program::valid_interval(a,b));
    b=node(1);b.q(0)=NAN;assert(!Program::valid_interval(a,b));
    b=node(1);b.v(0)=.18;assert(!Program::valid_interval(a,b));
    b=node(1);b.q(0)+=.001;assert(!Program::valid_interval(a,b));
    Program first(id,2);a.v(0)=1e-9;assert(!first.append(a));
    Program last(id,2);assert(last.append(node(0))&&last.append(node(1))&&!last.finish());
    Program large(id,4098);assert(!large.append(node(0)));
    Decoder d;Command c;auto wire=request(1,1,1000);
    assert(d.push(reinterpret_cast<const char*>(&wire),64,c)==64&&!d.invalid);
    assert(c.frame==Frame::Program&&c.program_id==id&&!c.program&&c.action==Action::Start);
}
struct Rig {
    std::unique_ptr<Program> p=make_program();
    Controller controller;
    Input in;
    Command held;
    Rig(){
        in.now=1000000;in.measured=in.previous_target=home();
        in.feedback_valid=in.target_valid=in.manual_permit=in.drive_ready=true;
        for(int i=0;i<25;++i)tick();
        held={Action::Start,Frame::Program,0,0,max_speed,1,1,in.now+1000,0};
        held.program_id=id;held.program=p.get();
    }
    Output tick(const Command& command={}){
        const auto before=controller.status();
        in.sampled=in.now+=1000;
        auto out=controller.tick(in,command);
        if(out.target_valid){
            assert(peak(out.velocity-before.velocity)<=accel*dt+1e-10);
            assert(peak(out.velocity)<=joint_rate*max_speed+1e-10);
            int32_t counts[6];assert(as_counts(out.target,counts));
            in.measured=in.previous_target=measured_radians(counts);
        }
        return out;
    }
    Output keep(){held.action=Action::Continue;held.issued=in.now+1000;++held.sequence;return tick(held);}
};
void execution(int mode){
    Rig r;auto out=r.tick(r.held);
    for(int i=0;i<1100;++i)out=i%40?r.tick():r.keep();
    assert(out.state==State::Moving&&peak(out.velocity)>.02);
    Command command;
    if(mode==1)command={Action::Stop,Frame::Joint,0,0,0,1};
    if(mode==2)command.action=Action::Lost;
    if(mode==3){command=r.held;command.program_id++;command.issued=r.in.now+1000;++command.sequence;}
    if(mode)out=r.tick(command);
    for(int i=0;i<5000&&out.state!=State::Idle&&out.state!=State::Fault;++i){
        if(mode==0&&out.state==State::Moving&&i%40==0)out=r.keep();
        else out=r.tick();
    }
    if(mode==0){assert(out.state==State::Idle&&peak(out.target-r.p->goal())<1e-12);}
    else{
        assert(out.state==(mode==1?State::Idle:State::Fault));
        assert(out.target(0)<r.p->goal()(0)-.02);
    }
    if(mode==0){out=r.keep();assert(out.state==State::Idle&&peak(out.target-r.p->goal())<1e-12);}
}
struct Link {
    int ends[2]{};axis_field *field=nullptr;
    axis_feedback feedback{};axis_output out{};
    Time echo=0;bool ack=false;
    P xyz=P::Zero();
    Link(){
        assert(!socketpair(AF_UNIX,SOCK_SEQPACKET,0,ends));
        field=axis_field_open(ends[0]);assert(field);
        feedback.feedback_valid=feedback.target_synced=feedback.drives_ready=feedback.manual_permit=1;
        assert(as_counts(home(),feedback.actual));std::copy_n(feedback.actual,6,feedback.previous);
        for(int i=0;i<25;++i)cycle();
        assert(out.stationary&&echo);
    }
    ~Link(){axis_field_close(field);close(ends[0]);close(ends[1]);}
    void drain(){
        char bytes[136];
        for(;;){
            const auto n=recv(ends[1],bytes,sizeof bytes,MSG_DONTWAIT);
            if(n<0)break;
            if(n==104){std::memcpy(&echo,bytes,8);std::memcpy(xyz.data(),bytes+80,24);}
            else{
                assert(n==32);ROS_msg_header h;Time got,count;
                std::memcpy(&h,bytes,16);std::memcpy(&got,bytes+16,8);std::memcpy(&count,bytes+24,8);
                assert(h.msg_length==28&&h.msg_type==program_commit_type&&h.comm_type==3&&!h.reply_code&&got==id&&count==151);
                ack=true;
            }
        }
    }
    void cycle(){
        feedback.measured_us=feedback.monotonic_us+=1000;
        assert(axis_field_step(field,&feedback,&out));
        axis_field_publish(field,&feedback,&out);
        std::copy_n(out.next,6,feedback.actual);std::copy_n(out.next,6,feedback.previous);
        assert(axis_field_io(field));drain();
    }
    template<class T> bool send_packet(const T& p){
        assert(send(ends[1],&p,sizeof p,0)==ssize_t(sizeof p));
        const bool ok=axis_field_io(field);drain();return ok;
    }
    void upload(){
        JogFrame start{{60,program_begin_type,2,0},id,151,0,0,0,0,0,0,0};
        assert(send_packet(start));
        for(unsigned i=0;i<=150;++i){
            const auto n=node(i);
            ProgramNodeFrame packet{{132,program_node_type,2,0},id,i,n.t,{},{}};
            std::copy_n(n.q.data(),6,packet.q);std::copy_n(n.v.data(),6,packet.v);
            assert(send_packet(packet));cycle();assert(out.state==int(State::Idle));
        }
        start.header.msg_type=program_commit_type;assert(send_packet(start));assert(ack);
    }
};
void tool_binding(){
    Link r;
    const Q q=measured_radians(r.feedback.actual);
    const Pose builtin=tcp(q);
    struct Packet {ROS_msg_header header;double m[3];};
    Packet pkt{{36,0x4a470120,2,0},{-.012,.001,.222}},ack{};
    assert(send(r.ends[1],&pkt,sizeof pkt,0)==sizeof pkt);
    assert(axis_field_io(r.field));
    assert(recv(r.ends[1],&ack,sizeof ack,MSG_DONTWAIT)==sizeof ack);
    assert(ack.header.comm_type==3&&!std::memcmp(ack.m,pkt.m,sizeof pkt.m));
    const Time prior=r.echo;
    for(int i=0;i<21&&r.echo==prior;i++)r.cycle();
    assert(r.echo>prior);
    const P want=builtin.p+builtin.r*(P(-.012,.001,.222)-Eigen::Map<const P>(spec::joints[spec::end-1].t));
    assert((r.xyz/1000.-want).norm()<1e-10);
    assert((tcp(q).p-builtin.p).norm()<1e-10);
    {
        ToolScope bind(pkt.m);
        for(int j=0;j<6;++j){
            const P diff=(tcp(q+1e-6*Q::Unit(j)).p-tcp(q-1e-6*Q::Unit(j)).p)/2e-6;
            assert((diff-jacobian(q).col(j).head<3>()).norm()<1e-8);
        }
    }
    assert(!r.send_packet(pkt));
    Link next;assert((next.xyz/1000.-builtin.p).norm()<1e-10);
    pkt.m[1]=NAN;assert(!next.send_packet(pkt));
}
void transport(){
    Link r;r.upload();
    auto cmd=request(1,1,r.echo);assert(r.send_packet(cmd));r.cycle();
    assert(r.out.state==int(State::Moving));
    for(int i=0;i<3300&&r.out.state!=int(State::Idle);++i){
        if(i%40==0&&r.out.state==int(State::Moving)){
            ++cmd.sequence;cmd.echo_us=r.echo;assert(r.send_packet(cmd));
        }
        r.cycle();
    }
    assert(r.out.state==int(State::Idle));
    auto repeat=request(2,1,r.echo);assert(r.send_packet(repeat));
    r.feedback.measured_us=r.feedback.monotonic_us+=1000;
    axis_field_step(r.field,&r.feedback,&r.out);
    assert(r.out.state!=int(State::Moving)&&!axis_field_io(r.field));
}
void rejected_upload(){
    Link r;
    JogFrame start{{60,program_begin_type,2,0},id,151,0,0,0,0,0,0,0};
    assert(r.send_packet(start));
    ProgramNodeFrame bad{{132,program_node_type,2,0},id,1,0,{},{}};
    assert(!r.send_packet(bad)&&!r.ack);
}
}
int main(){
    validation();
    for(int mode=0;mode<5;++mode)execution(mode);
    tool_binding();transport();rejected_upload();
    std::puts("PASS immutable program Hermite limits, execution, release/loss/mutation, upload ACK and no replay");
}
