#pragma once
#include <cstdint>

// The local connection is a software motion permission, not physical enable.
// This module never requests drive power, resets a drive, or controls I/O.
// Prepare synchronously BEFORE opening EtherCAT/requesting servo enable. A
// negative result means startup must stop. This only binds the local listener.
int speed_jog_prepare_server(std::uint32_t operator_uid);
// One non-RT thread runs this loop after successful preparation. It owns the
// listener descriptor, including on an error return. Only the cyclic thread
// may call tick; it must write targets to PDO 607A exactly when tick returns true.
int speed_jog_run_server(int listener,std::uint32_t operator_uid);
// Convenience wrapper; hardware-owning entrypoints should use prepare/run so
// failure to bind can be checked before their hardware startup.
int speed_jog_start_server(std::uint32_t operator_uid);
// Optional RT-only software readiness recovery. permitted must recheck the
// runtime-feedback latch and that no power operation is pending; commit is a
// nonblocking, infallible software-state update, with no device/PDO writes.
// It is called only after the same explicit RESET wins the atomic unlock.
struct SpeedJogRuntimeRecovery {
    void *context=nullptr;
    bool (*permitted)(void*)=nullptr;
    void (*commit)(void*,std::uint64_t sampled_us)=nullptr;
};
bool speed_jog_tick(const std::int32_t actual[6],const std::int32_t previous[6],
                    const std::uint16_t states[6],const std::int8_t modes[6],
                    const std::int8_t displays[6],bool communication_ready,
                    bool initialized,std::uint64_t now_us,std::int32_t targets[6],
                    const SpeedJogRuntimeRecovery *recovery=nullptr);
// A session connected before initialization/readiness is rejected without
// locking the process. The operator must explicitly connect again once ready.
// Latches software position holding. It is not a safety stop. A separate,
// explicitly requested and RT-validated software reset is required to clear it.
void speed_jog_stop_request();
// RT only, before tick. Admission uses the preceding good sample only.
bool speed_jog_idle_before_gap(std::uint64_t sample);
void speed_jog_drop_idle_session();
bool speed_jog_idle_unchanged(const std::int32_t actual[6],const std::int32_t previous[6]);
enum class SpeedJogResetResult:int {
    Pending=0,Success=1,Busy=2,NotLocked=3,SessionActive=4,NotReady=5,
    StaleFeedback=6,Unstable=7,Following=8,Geometry=9,Expired=10,
    Cancelled=11,Unknown=12,InvalidRequest=13
};
// Non-RT callers use the controller's monotonic microsecond clock. At most one
// request is pending; zero means busy. Invalid times receive a completed ID
// with InvalidRequest. Results retain only the most recently accepted ID.
// deadline must be after now and no more than one second away.
std::uint64_t speed_jog_request_reset(std::uint64_t now_us,std::uint64_t deadline_us);
SpeedJogResetResult speed_jog_reset_result(std::uint64_t id);
// True guarantees this request cannot subsequently unlock. False means it is
// already complete/superseded: inspect the result rather than claiming cancel.
bool speed_jog_cancel_reset(std::uint64_t id);
// Startup only, BEFORE launching server/RT threads; preserves an old software
// fault across a binary upgrade. Does not open hardware or reset any drive.
void speed_jog_restore_lock(int reason);

struct SpeedJogStatus {
    std::int32_t actual[6]{};
    std::uint16_t drive_states[6]{};
    std::int8_t modes[6]{},displays[6]{};
    std::uint64_t sampled_us=0;
    bool communication_ready=false,initialized=false,ready=false;
    bool locked=false,session=false;
    int state=0,reason=0; // jog::State and jog::Reason numeric values
    // Latest actual fault-trigger sample, retained across software resets.
    // Zero means no trigger was sampled in this process (including restore_lock).
    std::uint64_t fault_us=0;
    int fault_reason=0;
    std::int32_t fault_actual[6]{},fault_target[6]{};
};
// Non-RT, read-only: no socket, file I/O, permission grant, or allocation.
// True supplies a coherent RT snapshot, including when no session exists.
// False means no sample yet or concurrent publication; *out is unchanged.
// ready reports drive/feedback CSP readiness, not software motion permission.
// Callers must independently check sampled_us for freshness.
bool speed_jog_read_status(SpeedJogStatus *out);
// RT only, after this cycle's tick. Grants gripper I/O only with fresh ready
// feedback, >=100 ms stationary/converged arm, no software lock and no motion.
// This does not grant arm motion or assert a physical safety interlock.
bool speed_jog_gripper_permitted(std::uint64_t sampled_us);

#ifdef SPEED_JOG_TESTING
// Offline socket-pair harness only; absent from the production build.
bool speed_jog_test_attach(int fd); // takes descriptor ownership only on success
void speed_jog_test_io();
void speed_jog_test_reset();       // no concurrent callers; no active session
bool speed_jog_test_busy();
bool speed_jog_test_locked();
int speed_jog_test_state();
int speed_jog_test_reason();
void speed_jog_test_before_commit(void (*hook)());
void speed_jog_test_before_reset_commit(void (*hook)());
void speed_jog_test_set_monotonic_us(std::uint64_t now_us);
#endif
