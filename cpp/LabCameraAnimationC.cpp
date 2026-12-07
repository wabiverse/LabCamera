/*------------------------------------------------------------------------------
    Copyright (c) 2024 Nick Porcino, All rights reserved.
    License is MIT: http://opensource.org/licenses/MIT

    LabCameraAnimationC — the C surface over lc::TransitionController.
 */

#include "LabCamera/LabCameraAnimationC.h"
#include "LabCamera/LabCameraAnimation.h"

#include <new>

struct lc_transition {
    lc::TransitionController impl;
};

namespace {

lc::Ease toCpp(lc_ease easing)
{
    switch (easing) {
        case lc_ease_linear:  return lc::Ease::Linear;
        case lc_ease_in:      return lc::Ease::In;
        case lc_ease_out:     return lc::Ease::Out;
        case lc_ease_in_out:  return lc::Ease::InOut;
    }
    return lc::Ease::InOut;
}

lc_transition_status toC(lc::TransitionStatus status)
{
    switch (status) {
        case lc::TransitionStatus::Active:    return lc_transition_status_active;
        case lc::TransitionStatus::Completed: return lc_transition_status_completed;
        case lc::TransitionStatus::Cancelled: return lc_transition_status_cancelled;
    }
    return lc_transition_status_cancelled;
}

} // namespace

extern "C" {

lc_transition* lc_transition_create(void)
{
    return new (std::nothrow) lc_transition();
}

void lc_transition_free(lc_transition* transition)
{
    delete transition;
}

void lc_transition_begin(lc_transition* transition, lc_camera* camera,
                         lc_v3f position, lc_quatf orientation,
                         float seconds, lc_ease easing)
{
    if (!transition || !camera) {
        return;
    }
    lc::Pose target;
    target.position = position;
    target.orientation = orientation;
    transition->impl.begin(*camera, target, seconds, toCpp(easing));
}

lc_transition_status lc_transition_update(lc_transition* transition,
                                          lc_camera* camera, float dt)
{
    if (!transition || !camera) {
        return lc_transition_status_cancelled;
    }
    return toC(transition->impl.update(*camera, dt));
}

void lc_transition_finish(lc_transition* transition, lc_camera* camera)
{
    if (!transition || !camera) {
        return;
    }
    transition->impl.finish(*camera);
}

void lc_transition_cancel(lc_transition* transition)
{
    if (!transition) {
        return;
    }
    transition->impl.cancel();
}

bool lc_transition_active(const lc_transition* transition)
{
    return transition != nullptr && transition->impl.active();
}

float lc_transition_progress(const lc_transition* transition)
{
    return transition != nullptr ? transition->impl.progress() : 0.f;
}

lc_pose lc_pose_looking_at(lc_v3f position, lc_v3f target, lc_v3f up)
{
    const lc::Pose pose = lc::poseLookingAt(position, target, up);
    lc_pose result;
    result.position = pose.position;
    result.orientation = pose.orientation;
    return result;
}

} // extern "C"
