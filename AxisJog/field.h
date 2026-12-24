#ifndef AXIS_JOG_FIELD_H
#define AXIS_JOG_FIELD_H
#include "controller.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Control host owns the servo cycle and independent stopping mechanism.
 * Open once with a connected local SOCK_SEQPACKET descriptor. No TCP,
 * power, fault reset, digital I/O or driver access in this module.
 * The caller keeps ownership of fd. Destroy only outside the cyclic task.
 * This session cannot reconnect or resume an interrupted gesture. */
typedef struct axis_field axis_field;
/* Optional single-client listener, outside the cyclic task. The controller
 * owns /run/axis-jog and supplies the UID of the authorised SSH account. */
int axis_field_listener(uint32_t operator_uid);
int axis_field_accept(int listener,uint32_t operator_uid);
axis_field *axis_field_open(int fd);
void axis_field_close(axis_field *link);
/* Pump the transport from a single NON-RT worker (about every 1 ms).
 * A zero return ends this connection. Keep stepping through a controlled stop. */
int axis_field_io(axis_field *link);
void axis_field_disconnect(axis_field *link);
/* Cyclic caller's last cancellation check before a Moving submission.
 * A true result grants no permission. Do not gate braking on this check. */
int axis_field_motion_current(axis_field *link);
/* One cyclic caller computes first. Publish that cycle's measured status
 * only after the host accepted any required submission, never on failure. */
int axis_field_step(axis_field *link,const axis_feedback *sample,axis_output *out);
/* Discard an unsubmitted Moving step and consume a concurrent release/loss
 * at the same sample time. No other use of the checkpoint is allowed. */
int axis_field_cancel_step(axis_field *link,const axis_feedback *sample,axis_output *out);
void axis_field_publish(axis_field *link,const axis_feedback *sample,const axis_output *out);
#ifdef __cplusplus
}
#endif
#endif
