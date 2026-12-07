/*------------------------------------------------------------------------------
    Copyright (c) 2024 Nick Porcino, All rights reserved.
    License is MIT: http://opensource.org/licenses/MIT

    LabCameraAnimation — time-driven camera pose transitions.
 */

#include "LabCamera/LabCameraAnimation.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace lc {
namespace {

float clamp01(float v)
{
    return std::max(0.f, std::min(1.f, v));
}

lc_v3f lerp(lc_v3f a, lc_v3f b, float t)
{
    return {
        a.x + (b.x - a.x) * t,
        a.y + (b.y - a.y) * t,
        a.z + (b.z - a.z) * t
    };
}

lc_quatf normalize(lc_quatf q)
{
    const float n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (n < 1e-6f) {
        return { 0.f, 0.f, 0.f, 1.f };
    }
    return { q.x / n, q.y / n, q.z / n, q.w / n };
}

// Shortest-arc spherical interpolation. Flipping b when the dot product is
// negative keeps the path on the short side of the sphere.
lc_quatf slerp(lc_quatf a, lc_quatf b, float t)
{
    float d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (d < 0.f) {
        b = { -b.x, -b.y, -b.z, -b.w };
        d = -d;
    }

    if (d > 0.9995f) {
        return normalize({
            a.x + t * (b.x - a.x),
            a.y + t * (b.y - a.y),
            a.z + t * (b.z - a.z),
            a.w + t * (b.w - a.w)
        });
    }

    const float theta0 = std::acos(std::max(-1.f, std::min(1.f, d)));
    const float theta = theta0 * t;
    const float sinTheta = std::sin(theta);
    const float sinTheta0 = std::sin(theta0);
    const float s0 = std::cos(theta) - d * sinTheta / sinTheta0;
    const float s1 = sinTheta / sinTheta0;
    return normalize({
        s0 * a.x + s1 * b.x,
        s0 * a.y + s1 * b.y,
        s0 * a.z + s1 * b.z,
        s0 * a.w + s1 * b.w
    });
}

float ease(Ease easing, float t)
{
    t = clamp01(t);
    switch (easing) {
        case Ease::Linear:
            return t;
        case Ease::In:
            return t * t;
        case Ease::Out: {
            const float u = 1.f - t;
            return 1.f - u * u;
        }
        case Ease::InOut:
            return t * t * (3.f - 2.f * t);
    }
    return t;
}

} // namespace

void TransitionController::begin(lc_camera& camera, const Pose& target,
                                 float seconds, Ease easing)
{
    _from.position = camera.mount.transform.position;
    _from.orientation = normalize(camera.mount.transform.orientation);
    _to = target;
    _to.orientation = normalize(_to.orientation);
    _duration = std::max(0.f, seconds);
    _elapsed = 0.f;
    _progress = 0.f;
    _ease = easing;
    _active = true;
    _status = TransitionStatus::Active;

    if (_duration <= 0.f) {
        applyTarget(camera);
        _progress = 1.f;
        _active = false;
        _status = TransitionStatus::Completed;
    }
}

TransitionStatus TransitionController::update(lc_camera& camera, float dt)
{
    if (!_active) {
        return _status;
    }

    _elapsed += std::max(0.f, dt);
    const float t = _duration > 0.f ? _elapsed / _duration : 1.f;
    if (t >= 1.f) {
        _progress = 1.f;
        applyTarget(camera);
        _active = false;
        _status = TransitionStatus::Completed;
        return _status;
    }

    _progress = t;
    apply(camera, ease(_ease, t));
    _status = TransitionStatus::Active;
    return _status;
}

void TransitionController::finish(lc_camera& camera)
{
    if (!_active) {
        return;
    }
    applyTarget(camera);
    _progress = 1.f;
    _active = false;
    _status = TransitionStatus::Completed;
}

void TransitionController::cancel()
{
    if (!_active) {
        return;
    }
    _active = false;
    _status = TransitionStatus::Cancelled;
}

void TransitionController::apply(lc_camera& camera, float t) const
{
    const lc_v3f position = lerp(_from.position, _to.position, t);
    const lc_quatf orientation = slerp(_from.orientation, _to.orientation, t);
    lc_mount_set_view_transform_quat_pos(&camera.mount, orientation, position);
}

void TransitionController::applyTarget(lc_camera& camera) const
{
    lc_mount_set_view_transform_quat_pos(&camera.mount, _to.orientation, _to.position);
}

Pose poseLookingAt(lc_v3f position, lc_v3f target, lc_v3f up)
{
    lc_mount mount{};
    lc_mount_look_at(&mount, position, target, up);
    Pose pose;
    pose.position = mount.transform.position;
    pose.orientation = mount.transform.orientation;
    return pose;
}

void TourController::setKeyframes(std::vector<Keyframe> keyframes)
{
    _keyframes = std::move(keyframes);
    _transition.cancel();
    _index = 0;
    _holdElapsed = 0.f;
    _inHold = false;
    _active = false;
    _status = TransitionStatus::Cancelled;
}

void TourController::enqueue(const Keyframe& keyframe)
{
    _keyframes.push_back(keyframe);
}

void TourController::clear()
{
    _keyframes.clear();
    _transition.cancel();
    _index = 0;
    _holdElapsed = 0.f;
    _inHold = false;
    _active = false;
    _status = TransitionStatus::Cancelled;
}

void TourController::start(lc_camera& camera)
{
    _transition.cancel();
    _index = 0;
    _holdElapsed = 0.f;
    _inHold = false;

    if (_keyframes.empty()) {
        _active = false;
        _status = TransitionStatus::Completed;
        return;
    }

    _active = true;
    _status = TransitionStatus::Active;
    beginSegment(camera);
}

void TourController::beginSegment(lc_camera& camera)
{
    if (_index >= _keyframes.size()) {
        _active = false;
        _status = TransitionStatus::Completed;
        return;
    }

    const Keyframe& keyframe = _keyframes[_index];
    _transition.begin(camera, keyframe.pose, keyframe.seconds, keyframe.ease);
    _inHold = !_transition.active();
    _holdElapsed = 0.f;
}

TransitionStatus TourController::update(lc_camera& camera, float dt)
{
    if (!_active) {
        return _status;
    }

    const float step = std::max(0.f, dt);

    if (_inHold) {
        _holdElapsed += step;
        if (_holdElapsed + 1e-6f >= _keyframes[_index].holdSeconds) {
            _holdElapsed = 0.f;
            _inHold = false;
            advance(camera);
        }
        return _status;
    }

    _transition.update(camera, step);
    if (_transition.active()) {
        return _status;
    }

    if (_keyframes[_index].holdSeconds > 0.f) {
        _inHold = true;
        _holdElapsed = 0.f;
    } else {
        advance(camera);
    }
    return _status;
}

void TourController::advance(lc_camera& camera)
{
    ++_index;
    if (_index >= _keyframes.size()) {
        if (_loop && !_keyframes.empty()) {
            _index = 0;
            beginSegment(camera);
        } else {
            _active = false;
            _status = TransitionStatus::Completed;
        }
        return;
    }
    beginSegment(camera);
}

void TourController::cancel(lc_camera& camera)
{
    (void)camera;
    if (!_active) {
        return;
    }
    _transition.cancel();
    _active = false;
    _status = TransitionStatus::Cancelled;
    _inHold = false;
    _holdElapsed = 0.f;
}

float TourController::progress() const
{
    if (_keyframes.empty()) {
        return 0.f;
    }
    if (_status == TransitionStatus::Completed) {
        return 1.f;
    }
    if (_index >= _keyframes.size()) {
        return 1.f;
    }

    float fraction = 0.f;
    if (_inHold) {
        fraction = 1.f;
    } else if (_transition.active()) {
        fraction = _transition.progress();
    } else {
        // The segment completed and its hold is about to begin.
        fraction = 1.f;
    }
    return std::min(1.f, ((float)_index + fraction) / (float)_keyframes.size());
}

float TourController::segmentProgress() const
{
    if (_keyframes.empty() || _index >= _keyframes.size()) {
        return 0.f;
    }
    if (_inHold) {
        return 1.f;
    }
    return _transition.progress();
}

} // namespace lc
