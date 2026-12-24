#ifndef AXIS_JOG_CONTROLLER_H
#define AXIS_JOG_CONTROLLER_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Fixed ABI for the site's existing cyclic task. No Ethernet/IO ownership.
 * One instance per controller. Create and destroy only outside the cyclic task.
 * Physical data and permissives must come from the commissioned host. */
typedef struct axis_jog axis_jog;
typedef struct {
    int32_t actual[6], previous[6];
    uint64_t monotonic_us, measured_us;
    uint8_t feedback_valid, target_synced, manual_permit, drives_ready;
} axis_feedback;
typedef struct {
    int32_t next[6];
    int32_t state,reason;
    uint64_t press;
    uint8_t ros_joint_state[60];
    uint8_t target_valid, feedback_valid, stop_requested, stationary;
} axis_output;
axis_jog *axis_jog_create(void);
void axis_jog_destroy(axis_jog *ctx);
/* Cyclic-thread-only checkpoint. Neither side may be shared with the worker. */
void axis_jog_checkpoint(axis_jog *dest,const axis_jog *source);
/* RT-only binding to an immutable jog::Program owned by the field session.
 * The worker must publish it before the command and retain it through braking. */
void axis_jog_bind_program(axis_jog *ctx,const void *program);
/* Read-only connection starts with no session, no targets, no power request.
 * This function only accepts actual positions and returns a type-10 sample. */
int axis_jog_observe(const int32_t actual[6],uint64_t now_us,uint64_t measured_us,
                     uint8_t valid,axis_output *result);
/* command = one complete negotiated jog extension frame or NULL, never a
 * trajectory point. Loss of transport must be signalled even without data.
 * A zero result forbids use of next[]. The independent stop owner must
 * handle stop_requested. No software fault reset or power-on is exposed. */
int axis_jog_cycle(axis_jog *ctx,const axis_feedback *sample,const uint8_t *command,
                   uint32_t length,uint8_t session_alive,axis_output *result);
#ifdef __cplusplus
}
#endif
#endif
