#pragma once
#include <Eigen/Dense>
#include <array>
#include <cstdint>
#include "model_config.hpp"

namespace jog {
using Q=Eigen::Matrix<double,6,1>;
using J=Eigen::Matrix<double,6,6>;
using P=Eigen::Vector3d;
// Tool coordinates are immutable for a control connection. The worker (upload
// checks) and cyclic thread (IK) each bind the same vector only for this call.
struct ToolScope {
    inline static thread_local const double* current=nullptr;
    const double* previous;
    explicit ToolScope(const double* xyz):previous(current){current=xyz;}
    ~ToolScope(){current=previous;}
    ToolScope(const ToolScope&)=delete;
    ToolScope& operator=(const ToolScope&)=delete;
};
using R=Eigen::Matrix3d;
using Time=std::uint64_t;  // monotonic microseconds on the controller
constexpr double dt=.001, accel=.40, pi=3.141592653589793;
constexpr double jog_decel=.80; // rad/s², manual stop only
constexpr int max_speed=40;
constexpr double counts_per_turn=524288., joint_rate=pi/180.;
constexpr Time silence=120000, max_hold=90000000;
constexpr Time tracking_window=100000; // bounded software lag budget, not a measured drive delay
enum class State:int { Sync, Idle, Moving, Braking, Settling, Fault };
enum class Reason:int { None, Released, Timeout, Link, Limit, Singular, Feedback,
                         Interlock, Following, Protocol, Deadline, Expired, Unsynced, Settle, Geometry };
enum class Action:int { None, Start, Continue, Stop, Lost };
enum class Frame:int { Joint, Base, Tool, Point, Program };
class Program;
struct Input {
    Q measured=Q::Zero(),previous_target=Q::Zero();
    Time now=0,sampled=0;
    bool feedback_valid=false, target_valid=false, manual_permit=false, drive_ready=false;
};
struct Command {
    Action action=Action::None;
    Frame frame=Frame::Joint;
    int axis=0,sign=0,speed=0;
    Time token=0,sequence=0,issued=0;
    int preset=0; // local simulator stroke limit; field protocol requires zero
    Q goal=Q::Zero(); // absolute joint radians, only for a held MoveJ
    Time program_id=0;
    const Program *program=nullptr; // immutable, session-owned, never a wire pointer
};
struct Output {
    State state=State::Sync;
    Reason reason=Reason::None;
    Q target=Q::Zero(),velocity=Q::Zero();
    bool target_valid=false;
    Time token=0;
};
struct Pose {P p;R r;};
Pose tcp(const Q&);
J jacobian(const Q&);
// Fixed-size directional inverse; matrix/request must use the same units/weights.
bool inverse_velocity(const J& matrix,const Q& request,Q& solution);
bool geometry_ok(const Q&);
// The 1 mm planning buffer is not a collision. Feedback may lie inside it,
// but overlapping model envelopes, joint bounds and the floor remain invalid.
bool geometry_feedback_ok(const Q&);
// A manual jog inside the buffer may only preserve/increase EACH clearance.
// Once outside, that constraint cannot be crossed back into the buffer.
bool geometry_transition_ok(const Q& from,const Q& to,bool vertical_retreat=false);
Q measured_radians(const std::int32_t* inc);
bool as_counts(const Q&,std::int32_t* inc);

class Controller {
    struct IssuedTarget {Q q=Q::Zero();Time at=0;};
    std::array<IssuedTarget,256> history{};
    std::size_t history_first=0,history_size=0;
    Output o;
    Command held;
    Pose start_pose{P::Zero(),R::Identity()};
    double point_time=0.;
    double program_rate=1.;
    double jog_ceiling=joint_rate*max_speed;
    Q origin=Q::Zero(),quiet_low=Q::Zero(),quiet_high=Q::Zero(),idle_synced_target=Q::Zero();
    Time last=0,last_sample=0,began=0,settling=0;
    Time still_since=0,first_still_sample=0;
    int quiet=0;
    bool latch=false,issued_motion=false,vertical_retreat=false;
    void stop(Reason,bool);
    void fault(Reason);
    bool accept(const Command&,Time);
    bool integrate(const Input&,double step);
    void remember(const Q&,Time);
    bool follows(const Input&);
    bool quiet_window()const{
        // Twenty distinct 1 kHz samples span at least nineteen intervals.
        return quiet>=20&&last-still_since>=19000&&last_sample-first_still_sample>=19000;
    }
public:
    const Output& tick(const Input&,const Command& command={});
    const Output& status()const{return o;}
    bool settled()const{return o.state==State::Idle&&quiet_window();}
};
}
