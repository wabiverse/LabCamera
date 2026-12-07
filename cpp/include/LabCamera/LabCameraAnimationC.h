/*------------------------------------------------------------------------------
    Copyright (c) 2024 Nick Porcino, All rights reserved.
    License is MIT: http://opensource.org/licenses/MIT

    LabCameraAnimationC — the C surface over lc::TransitionController.

    This is a wrapper, not a second implementation. It exists so a Swift target
    that speaks the plain C header (without C++ interoperability) can drive the
    same transition controller the C++ sample uses.

    The library never reads a clock; the host supplies dt to
    lc_transition_update(). A transition captures the camera's current pose on
    lc_transition_begin(), so a new target mid-flight retargets from where the
    camera is now. lc_transition_cancel() stops at the current pose;
    lc_transition_finish() lands on the target.

    Input preempts animation: the host cancels or finishes a transition when a
    gesture begins.
 */

#ifndef LABCAMERA_ANIMATION_C_H
#define LABCAMERA_ANIMATION_C_H

#include "LabCamera/LabCamera.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct lc_transition lc_transition;

typedef enum {
    lc_ease_linear = 0,   /* no ease at either end */
    lc_ease_in,           /* ease at the beginning */
    lc_ease_out,          /* ease at the end */
    lc_ease_in_out        /* ease at both ends */
} lc_ease;

typedef enum {
    lc_transition_status_active = 0,
    lc_transition_status_completed,
    lc_transition_status_cancelled
} lc_transition_status;

typedef struct {
    lc_v3f position;
    lc_quatf orientation;
} lc_pose;

lc_transition* lc_transition_create(void);
void lc_transition_free(lc_transition* transition);

void lc_transition_begin(lc_transition* transition, lc_camera* camera,
                         lc_v3f position, lc_quatf orientation,
                         float seconds, lc_ease ease);

lc_transition_status lc_transition_update(lc_transition* transition,
                                          lc_camera* camera, float dt);
void lc_transition_finish(lc_transition* transition, lc_camera* camera);
void lc_transition_cancel(lc_transition* transition);

bool  lc_transition_active(const lc_transition* transition);
float lc_transition_progress(const lc_transition* transition);

lc_pose lc_pose_looking_at(lc_v3f position, lc_v3f target, lc_v3f up);

#ifdef __cplusplus
}
#endif

#endif /* LABCAMERA_ANIMATION_C_H */
