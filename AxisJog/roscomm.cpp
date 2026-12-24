#include "roscomm.hpp"
#include <algorithm>
namespace jog {
size_t Decoder::push(const char* data,size_t n,Command& out){
    out={};
    if(invalid){out.action=Action::Lost;return 0;}
    const size_t len=std::min(n,tail.size()-filled);
    if(!len)return 0;
    std::memcpy(tail.data()+filled,data,len);
    filled+=len;
    if(filled==tail.size()){
        JogFrame f{};
        std::memcpy(&f,tail.data(),sizeof f);
        filled=0;
        if(f.header.msg_type==program_type){
            if(f.header.msg_length!=60||f.header.comm_type!=ROS_COM_TYPE_SRV_REQ||
               f.header.reply_code||!f.token||!f.sequence||!f.echo_us||
               f.axis||f.sign||f.speed||f.reserved){
                invalid=true;out.action=Action::Lost;return len;
            }
            out={f.sequence==1?Action::Start:Action::Continue,Frame::Program,
                 0,0,max_speed,f.token,f.sequence,f.echo_us,0};
            out.program_id=std::uint32_t(f.action)|(Time(std::uint32_t(f.frame))<<32);
            if(!out.program_id||out.program_id>=(Time(1)<<53)){
                invalid=true;out.action=Action::Lost;
            }
            return len;
        }
        if(f.header.msg_type==point_type){
            if(f.header.msg_length!=60||f.header.comm_type!=ROS_COM_TYPE_SRV_REQ||
               !f.token||!f.sequence||!f.echo_us||f.header.reply_code<1||
               f.header.reply_code>max_speed){
                invalid=true;out.action=Action::Lost;return len;
            }
            out={f.sequence==1?Action::Start:Action::Continue,Frame::Point,
                 0,0,f.header.reply_code,f.token,f.sequence,f.echo_us,0};
            const std::int32_t words[]={f.action,f.frame,f.axis,f.sign,f.speed,f.reserved};
            for(int i=0;i<6;++i)out.goal(i)=words[i]*1e-6;
            return len;
        }
        if(f.header.msg_length!=60||f.header.msg_type!=command_type||
           f.header.comm_type!=ROS_COM_TYPE_SRV_REQ||f.header.reply_code!=0||
           (f.frame==int(Frame::Point)||f.frame==int(Frame::Program))||
           (f.reserved&&(!bench_steps||f.reserved<1||f.reserved>3||f.action>2))||
           f.action<1||f.action>4){
            invalid=true;
            out.action=Action::Lost;
        }else out={Action(f.action),Frame(f.frame),f.axis,f.sign,f.speed,f.token,f.sequence,f.echo_us,f.reserved};
    }
    return len;
}
ROS_msg_joint_data feedback(const Q& q){
    ROS_msg_joint_data msg{};
    msg.header={56,ROS_MSG_TYPE_JOINT,ROS_COM_TYPE_TOPIC,ROS_REPLY_TYPE_INVALID};
    msg.joints={float(q(0)),float(q(1)),float(q(2)),float(q(3)),float(q(4)),float(q(5))};
    return msg;
}
ServoResult CyclicTask::cycle(const ServoSample& s,const Command& c){
    const Q actual=measured_radians(s.actual);
    Input in;
    in.measured=actual;in.previous_target=measured_radians(s.target);
    in.now=s.now_us;in.sampled=s.sample_us;
    in.feedback_valid=s.valid;in.target_valid=s.synchronized;
    in.manual_permit=s.permitted;in.drive_ready=s.enabled;
    ServoResult result;
    result.state=controller.tick(in,c);
    if(s.valid&&s.sample_us<=s.now_us&&s.now_us-s.sample_us<=3000)
        result.feedback=feedback(actual);
    result.valid=result.state.target_valid&&as_counts(result.state.target,result.next);
    return result;
}
}
