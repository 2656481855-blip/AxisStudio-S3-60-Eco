#pragma once
#include "jog.hpp"
#include "reference/roscomm.h"
#include <array>
#include <cstring>
namespace jog {
// A distinct message type. Never send this to a legacy trajectory receiver.
// Local controller timestamps are echoed, never supplied by the wall clock.
constexpr int command_type=0x4a470101;
// Point frames share the request envelope. The fourth header word is the
// speed (degrees/sec); the six payload words are signed joint microradians.
constexpr int point_type=0x4a470102;
constexpr int program_type=0x4a470103;
constexpr int program_begin_type=0x4a470110,program_node_type=0x4a470111,program_commit_type=0x4a470112;
struct JogFrame {
    ROS_msg_header header;
    Time token,sequence,echo_us;
    std::int32_t action,frame,axis,sign,speed,reserved;
};
static_assert(sizeof(JogFrame)==64&&sizeof(ROS_msg_joint_data)==60,"unexpected host ABI");
struct ProgramNodeFrame {
    ROS_msg_header header;
    Time program_id,index,time_us;
    double q[6],v[6];
};
static_assert(sizeof(ProgramNodeFrame)==136,"unexpected program ABI");
struct Decoder {
    bool bench_steps=false;
    std::array<char,sizeof(JogFrame)> tail{};
    size_t filled=0;
    bool invalid=false;
    // Consume at most one frame. Caller can feed a split or coalesced stream.
    size_t push(const char* data,size_t n,Command& out);
};
ROS_msg_joint_data feedback(const Q& measured);

// One call from the 1 kHz owner. No allocations, network calls or IO-bit mappings.
// A site adapter has to supply the real sample, existing target and independent
// permissives. Unauthenticated network requests must never provide this block.
struct ServoSample {
    std::int32_t actual[6]{},target[6]{};
    Time now_us=0,sample_us=0;
    bool valid=false,synchronized=false,permitted=false,enabled=false;
};
struct ServoResult {
    Output state;
    ROS_msg_joint_data feedback{};
    std::int32_t next[6]{};
    bool valid=false;
};
struct CyclicTask {
    Controller controller;
    ServoResult cycle(const ServoSample&,const Command&);
};
}
