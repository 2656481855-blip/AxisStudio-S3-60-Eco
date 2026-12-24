#pragma once
#include <cstdint>

struct SpeedGripperMapping {
    std::uint8_t mask=0,open_value=0,close_value=0;
};
// Startup/non-RT. Mapping is explicit and immutable while running. This only
// prepares /run/axis-jog/gripper.sock; it never changes a process-image byte.
int speed_gripper_prepare_server(std::uint32_t operator_uid,SpeedGripperMapping mapping);
int speed_gripper_run_server(int listener,std::uint32_t operator_uid);
// RT only, AFTER speed_jog_tick. True commits exactly one explicit request and
// returns (current_output & ~mask) | command_bits. The caller must immediately
// write that byte once, then finish after domain_queue/master_send have returned.
// A winning cancellation/expiry prevents begin; cancellation after begin cannot
// undo an already committed write. Never use output/id after a false return.
bool speed_gripper_begin(std::uint8_t current_output,std::uint64_t sampled_us,
                         std::uint8_t *output,std::uint64_t *request_id);
// Success acknowledges cyclic write/send, NOT physical jaw position. A send
// error may be partial: keep the already written latch, report uncertainty and
// apply the host's software fault handling; never automatically reverse/retry.
void speed_gripper_finish(std::uint64_t request_id,bool send_ok);

#ifdef SPEED_JOG_TESTING
enum class SpeedGripperResult:int {
    Pending=0,Committed=1,Success=2,Busy=3,NotReady=4,Expired=5,
    Cancelled=6,SendFailed=7,InvalidMapping=8,InvalidRequest=9,Unknown=10
};
void speed_gripper_test_reset(SpeedGripperMapping mapping);
void speed_gripper_test_set_monotonic_us(std::uint64_t now_us); // zero uses the real clock
std::uint64_t speed_gripper_test_request(bool close,std::uint64_t now,std::uint64_t deadline);
SpeedGripperResult speed_gripper_test_result(std::uint64_t id);
bool speed_gripper_test_cancel(std::uint64_t id);
void speed_gripper_test_serve(int fd); // connected anonymous socket pair
void speed_gripper_test_before_commit(void (*hook)());
void speed_gripper_test_after_permission(void (*hook)());
#endif
