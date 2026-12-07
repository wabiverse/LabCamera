/*------------------------------------------------------------------------------
    Copyright (c) 2024 Nick Porcino, All rights reserved.
    License is MIT: http://opensource.org/licenses/MIT

    LabCameraAnimation — time-driven camera pose transitions.

    The interaction controller is input-driven: it begins, updates and ends a
    gesture from pointer or device deltas. This header is the other half: a
    transition captures the camera's current pose and interpolates position
    (lerp) and orientation (shortest-arc slerp) to a target pose over a
    host-supplied duration.

    The library never reads a clock. Advance a transition with
    update(camera, dt); the host owns the frame time.

    Composition with input: input preempts animation. The host cancels or
    finishes a transition when a gesture begins. The animation layer never
    starts or owns a gesture, and the two must not mutate the same camera in
    the same frame.

    A transition starts from the pose the camera has when begin() is called,
    so a new target mid-flight retargets from where the camera is now. cancel()
    stops at the current pose; finish() lands on the target.

    A sequence of transitions is a tour: each segment starts from the pose the
    previous one ended at. That sequencer is a separate, thin layer; this
    header deliberately contains only the single-segment primitive.
 */

#ifndef LABCAMERA_ANIMATION_H
#define LABCAMERA_ANIMATION_H

#include "LabCamera/LabCamera.h"

#include <cstddef>
#include <vector>

namespace lc {

/// A camera mount pose: position plus orientation. Optics are not part of a
/// transition; animating focal length or focus is a separate target type.
struct Pose {
    lc_v3f position = { 0.f, 0.f, 0.f };
    lc_quatf orientation = { 0.f, 0.f, 0.f, 1.f };
};

/// The four begin/end ease combinations:
///   Linear - no ease at either end
///   In     - ease at the beginning
///   Out    - ease at the end
///   InOut  - ease at both ends
enum class Ease {
    Linear,
    In,
    Out,
    InOut
};

enum class TransitionStatus {
    Active,
    Completed,
    Cancelled
};

class TransitionController {
public:
    TransitionController() = default;

    /// Capture the camera's current pose and transition to `target` over
    /// `seconds`. A second call replaces the active transition and starts
    /// from the camera's current pose. `seconds <= 0` snaps to the target.
    void begin(lc_camera& camera, const Pose& target, float seconds,
               Ease ease = Ease::InOut);

    /// Convenience for callers that have the target components separately.
    void begin(lc_camera& camera, lc_v3f position, lc_quatf orientation,
               float seconds, Ease ease = Ease::InOut) {
        Pose target;
        target.position = position;
        target.orientation = orientation;
        begin(camera, target, seconds, ease);
    }

    /// Advance by `dt` seconds. Returns Active while running, Completed when
    /// the target is reached, and Cancelled after cancel().
    TransitionStatus update(lc_camera& camera, float dt);

    /// Jump to the target pose and report Completed. No-op when inactive.
    void finish(lc_camera& camera);

    /// Stop at the current pose. The camera is not moved.
    void cancel();

    bool active() const { return _active; }
    float progress() const { return _progress; }
    const Pose& from() const { return _from; }
    const Pose& to() const { return _to; }

private:
    void apply(lc_camera& camera, float t) const;
    void applyTarget(lc_camera& camera) const;

    Pose _from;
    Pose _to;
    float _duration = 0.f;
    float _elapsed = 0.f;
    float _progress = 0.f;
    Ease _ease = Ease::InOut;
    TransitionStatus _status = TransitionStatus::Cancelled;
    bool _active = false;
};

/// Build the pose that looks from `position` toward `target`, with `up` as the
/// world up. The transition itself only interpolates poses; this is the
/// convenience the pan-to-click and tour callers need.
Pose poseLookingAt(lc_v3f position, lc_v3f target, lc_v3f up);

/// One destination in a tour. `seconds` is the travel time from wherever the
/// camera is when this segment starts; `holdSeconds` is the pause at the
/// destination before the next segment begins.
struct Keyframe {
    Pose pose;
    float seconds = 0.f;
    Ease ease = Ease::InOut;
    float holdSeconds = 0.f;
};

/// A thin sequencer over TransitionController. Each segment starts from the
/// camera's current pose, so keyframes carry destinations, not inter-segment
/// from-poses. The tour never reads a clock; the host supplies dt.
///
/// update() applies one dt step per call. A segment or hold boundary is
/// observed on the next call; dt is not carried across a boundary. That keeps
/// the sequencer simple and deterministic, and a camera tour is not sensitive
/// to a frame of boundary latency.
class TourController {
public:
    TourController() = default;

    /// Replace the keyframes and stop any active tour. The camera is not
    /// moved; call start() to begin.
    void setKeyframes(std::vector<Keyframe> keyframes);

    /// Append a destination. Safe while a tour is active; the new keyframe is
    /// reached after the current sequence.
    void enqueue(const Keyframe& keyframe);

    /// Remove every keyframe and stop the tour.
    void clear();

    /// Begin at keyframe zero from the camera's current pose. Restarts a tour
    /// that is already running. An empty tour reports Completed immediately.
    void start(lc_camera& camera);

    /// Advance one dt step through the current segment or hold. Returns Active,
    /// Completed, or Cancelled.
    TransitionStatus update(lc_camera& camera, float dt);

    /// Stop at the current pose. The camera is not moved.
    void cancel(lc_camera& camera);

    void loop(bool enabled) { _loop = enabled; }
    bool looping() const { return _loop; }

    bool active() const { return _active; }
    TransitionStatus status() const { return _status; }

    /// Progress through the current pass, in [0,1]. During a hold the current
    /// keyframe counts as complete. A loop resets this to zero at the start of
    /// the next pass.
    float progress() const;

    /// Progress through the current segment, in [0,1]. During a hold this is 1.
    float segmentProgress() const;

    std::size_t size() const { return _keyframes.size(); }
    std::size_t currentIndex() const { return _index; }

private:
    void beginSegment(lc_camera& camera);
    void advance(lc_camera& camera);

    std::vector<Keyframe> _keyframes;
    TransitionController _transition;
    std::size_t _index = 0;
    float _holdElapsed = 0.f;
    bool _inHold = false;
    bool _loop = false;
    bool _active = false;
    TransitionStatus _status = TransitionStatus::Cancelled;
};

} // namespace lc

#endif // LABCAMERA_ANIMATION_H
