#pragma once
#include "jog.hpp"
#include <array>

namespace jog {
// Immutable after finish(). Created/validated by the transport worker, never
// allocated, mutated or destroyed in the servo cycle.
struct ProgramNode { Time t=0; Q q=Q::Zero(),v=Q::Zero(); };
class Program {
    std::array<ProgramNode,4097> nodes_{};
    unsigned count_=0,filled_=0;
    Time id_=0;
    bool ready_=false;
public:
    static constexpr unsigned maximum_nodes=4097;
    static constexpr Time maximum_duration=85000000,maximum_interval=50000;
    Program(Time id,unsigned count):count_(count),id_(id){}
    Time id() const{return id_;}
    unsigned size() const{return count_;}
    unsigned filled() const{return filled_;}
    bool ready() const{return ready_;}
    double duration() const{return filled_?nodes_[filled_-1].t*1e-6:0.;}
    const Q& start() const{return nodes_[0].q;}
    const Q& goal() const{return nodes_[count_-1].q;}
    // Worker-only. A rejected node cannot create a ready trajectory.
    bool append(const ProgramNode& node);
    bool finish();
    // RT: bounded binary search and fixed-size cubic evaluation only.
    bool sample(double seconds,Q& q,Q& velocity) const;
    static void interpolate(const ProgramNode&,const ProgramNode&,double u,Q&,Q&);
    static bool valid_interval(const ProgramNode&,const ProgramNode&);
};
}
