/*------------------------------------------------------------------------------
    LabCameraInteraction.cpp
    Modern C++ interaction model for LabCamera.

    Reuses the rich mathematics from LabCamera.cpp (quaternion ops, ray
    intersection, projections) and the core lc_camera data structures.
    The legacy lc_interaction C API remains as-is for incremental migration.
 */

#include "LabCamera/LabCameraInteraction.h"
#include "LabCamera/LabCamera.h"

#include <algorithm>
#include <cmath>
#include <cfloat>
#include <vector>
#include <memory>
#include <numeric>

namespace lc {

// ============================================================================
// Internal math utilities
// ============================================================================

namespace detail {

const float PI = 3.14159265359f;

inline float clamp(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

inline float dot3(const lc_v3f& a, const lc_v3f& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline lc_v3f cross3(const lc_v3f& a, const lc_v3f& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

inline float length3(const lc_v3f& a) {
    return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
}

inline lc_v3f normalize3(const lc_v3f& a) {
    float l = 1.f / length3(a);
    return { a.x * l, a.y * l, a.z * l };
}

} // namespace detail

// ============================================================================
// Constraint implementations
// ============================================================================

float WorldUpConstraint::apply(lc_camera& cam) {
    lc_v3f currentUp = lc_rt_up(&cam.mount.transform);
    lc_v3f up = detail::normalize3(_up);
    lc_v3f currentUpNorm = detail::normalize3(currentUp);

    float d = detail::dot3(currentUpNorm, up);
    float deviation = 1.f - std::abs(d);

    if (deviation < 0.0001f) return deviation;

    // Re-orient keeping the current look direction but correcting up
    lc_v3f currentDir = lc_rt_forward(&cam.mount.transform);
    lc_v3f target = {
        cam.mount.transform.position.x + currentDir.x,
        cam.mount.transform.position.y + currentDir.y,
        cam.mount.transform.position.z + currentDir.z
    };
    lc_mount_look_at(&cam.mount, cam.mount.transform.position, target, up);
    return deviation;
}

float OrbitCenterConstraint::apply(lc_camera& cam) {
    lc_v3f dir = lc_rt_forward(&cam.mount.transform);
    float dx = _center.x - cam.mount.transform.position.x;
    float dy = _center.y - cam.mount.transform.position.y;
    float dz = _center.z - cam.mount.transform.position.z;
    float d = -detail::length3(lc_v3f{dx, dy, dz});
    if (d == 0) return 0;
    float ndx = dx / d; float ndy = dy / d; float ndz = dz / d;
    float dotProduct = dir.x * ndx + dir.y * ndy + dir.z * ndz;
    float deviation = 1.f + dotProduct;
    if (deviation < 0) deviation = -deviation;
    if (deviation < 0.0001f) return deviation;

    lc_mount_look_at(&cam.mount, cam.mount.transform.position, _center,
                     lc_v3f{0, 1, 0});
    return deviation;
}

float ScreenPointConstraint::apply(lc_camera& cam) {
    lc_v2f projected = lc_camera_project_to_viewport(
        &cam, lc_v2f{0, 0}, _vp.size, _targetPoint);

    float errX = _screenPos.x - projected.x;
    float errY = _screenPos.y - projected.y;
    float deviation = std::sqrt(errX * errX + errY * errY);

    if (deviation < 0.5f) return deviation;

    lc_v3f right = lc_rt_right(&cam.mount.transform);
    lc_v3f up = lc_rt_up(&cam.mount.transform);

    float normX = errX / _vp.size.x;
    float normY = errY / _vp.size.y;

    lc_mount_set_view_transform_quat_pos(
        &cam.mount, cam.mount.transform.orientation,
        lc_v3f{
            cam.mount.transform.position.x + right.x * normX * 20.f + up.x * normY * -20.f,
            cam.mount.transform.position.y + right.y * normX * 20.f + up.y * normY * -20.f,
            cam.mount.transform.position.z + right.z * normX * 20.f + up.z * normY * -20.f
        });

    return deviation;
}

// ============================================================================
// ConstraintModel
// ============================================================================

void ConstraintModel::addConstraint(std::unique_ptr<Constraint> c) {
    _constraints.push_back(std::move(c));
}

void ConstraintModel::removeConstraint(const char* name) {
    _constraints.erase(
        std::remove_if(_constraints.begin(), _constraints.end(),
                       [name](const std::unique_ptr<Constraint>& c) {
                           return c->name() == name;
                       }),
        _constraints.end());
}

void ConstraintModel::clear() {
    _constraints.clear();
}

bool ConstraintModel::solve(lc_camera& cam, int maxIterations, float epsilon) {
    if (_constraints.empty()) return true;

    for (int iter = 0; iter < maxIterations; ++iter) {
        float totalDeviation = 0.f;
        for (auto& c : _constraints) {
            totalDeviation += c->apply(cam);
        }
        totalDeviation /= static_cast<float>(_constraints.size());

        if (totalDeviation < epsilon) {
            return true;
        }
    }
    return false;
}

// ============================================================================
// InteractionController
// ============================================================================

InteractionController::InteractionController() {
    _settings.orbitSpeed = 0.5f;
    _settings.panTiltSpeed = 0.25f;
    _settings.dollySpeed = 0.2f;
    _settings.craneSpeed = 0.2f;
    _settings.inputBuffer = 4.0f;
    _settings.maxConstraintIterations = 20;
    _settings.constraintEpsilon = 0.001f;
}

void InteractionController::setWorldUpConstraint(lc_v3f up) {
    _worldUp = up;
}

void InteractionController::setOrbitCenterConstraint(lc_v3f center) {
    _orbitCenter = center;
}

std::unique_ptr<Gesture> InteractionController::beginGesture(
    lc_camera& cam, InteractionMode mode)
{
    auto gesture = std::make_unique<Gesture>();
    gesture->init(cam, _viewport, mode, _settings);

    // Inject controller-level constraints
    gesture->_orbitCenter = _orbitCenter;

    return gesture;
}

std::unique_ptr<Gesture> InteractionController::beginConstrainedGesture(
    lc_camera& cam, InteractionMode mode, lc_v3f hitPoint)
{
    auto gesture = beginGesture(cam, mode);
    gesture->_initialFocusPoint = hitPoint;
    return gesture;
}

// ============================================================================
// Gesture
// ============================================================================

Gesture::Gesture() {}

void Gesture::init(lc_camera& cam, ViewportConfig vp, InteractionMode mode,
                   const InteractionSettings& settings) {
    _viewport = vp;
    _mode = mode;
    _settings = settings;

    _initialCameraPosition = cam.mount.transform.position;
    _initialCameraOrientation = cam.mount.transform.orientation;
    _orbitCenter = {0, 0, 0};
    _initialized = true;
}

void Gesture::begin(lc_camera& cam, lc_v2f screenPos, lc_v2f viewport) {
    _initMousePos = screenPos;
    _prevMousePos = screenPos;

    // Compute orbit center along camera's forward direction
    lc_v3f forward = lc_rt_forward(&cam.mount.transform);
    float distance = 5.f;
    {
        float dx = cam.mount.transform.position.x - _orbitCenter.x;
        float dy = cam.mount.transform.position.y - _orbitCenter.y;
        float dz = cam.mount.transform.position.z - _orbitCenter.z;
        float d = std::sqrt(dx*dx + dy*dy + dz*dz);
        if (d > 0.01f) distance = d;
    }

    _orbitCenter = {
        cam.mount.transform.position.x - forward.x * distance,
        cam.mount.transform.position.y - forward.y * distance,
        cam.mount.transform.position.z - forward.z * distance
    };

    _initialFocusPoint = _orbitCenter;
}

void Gesture::update(lc_camera& cam, lc_v2f screenPos) {
    // Prevent updates for uninitialized gestures
    if (!_initialized) return;

    lc_v2f delta = {
        screenPos.x - _initMousePos.x,
        screenPos.y - _initMousePos.y
    };

    // Normalize by viewport size
    if (_viewport.size.x > 0) delta.x /= _viewport.size.x;
    if (_viewport.size.y > 0) delta.y /= -_viewport.size.y;

    switch (_mode) {
        case InteractionMode::Dolly:
            _applyDolly(cam, delta);
            break;
        case InteractionMode::Crane:
            _applyCrane(cam, delta);
            break;
        case InteractionMode::Orbit:
            _applyOrbit(cam, delta);
            break;
        case InteractionMode::PanTilt:
            _applyPanTilt(cam, delta);
            break;
        case InteractionMode::WASDMouseLook:
            _applyWASDMouseLook(cam, delta);
            break;
    }

    // Sanity check: verify camera hasn't diverged
    lc_v3f pos = cam.mount.transform.position;
    lc_v3f fwd = lc_rt_forward(&cam.mount.transform);
    float flen2 = fwd.x * fwd.x + fwd.y * fwd.y + fwd.z * fwd.z;

    if (flen2 < 0.001f ||
        !std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(pos.z))
    {
        // Divergence detected — restore initial state
        cam.mount.transform.position = _initialCameraPosition;
        cam.mount.transform.orientation = _initialCameraOrientation;
    }

    _prevMousePos = screenPos;
    _initMousePos = screenPos;
}

void Gesture::end(lc_camera& cam) {
    (void)cam;
    _initialized = false;
}

void Gesture::_applyDolly(lc_camera& cam, lc_v2f delta) {
    const lc_rigid_transform* cmt = &cam.mount.transform;
    lc_v3f right = lc_rt_right(cmt);
    lc_v3f forward = lc_rt_forward(cmt);

    // Dolly: lateral movement is always allowed
    // Forward/back is limited to not pass the focus point
    lc_v3f moveLateral = {
        right.x * (-delta.x * _settings.dollySpeed),
        right.y * (-delta.x * _settings.dollySpeed),
        right.z * (-delta.x * _settings.dollySpeed)
    };

    float amount = -delta.y * _settings.dollySpeed;

    // An orthographic view zooms instead, moving forward would change nothing on screen
    if (cam.projection == lc_projection_orthographic) {
        lc_v3f toCenter = {
            _orbitCenter.x - cmt->position.x,
            _orbitCenter.y - cmt->position.y,
            _orbitCenter.z - cmt->position.z
        };
        float distance = std::max(detail::length3(toCenter), 1.e-4f);
        cam.ortho_height.m *= std::max(0.01f, (distance - amount) / distance);
        amount = 0.f;
    }

    lc_v3f moveFB = {
        forward.x * amount,
        forward.y * amount,
        forward.z * amount
    };

    // Check forward movement doesn't pass the focus point
    float txd = cmt->position.x + moveFB.x;
    float tyd = cmt->position.y + moveFB.y;
    float tzd = cmt->position.z + moveFB.z;
    float dx = _orbitCenter.x - txd;
    float dy = _orbitCenter.y - tyd;
    float dz = _orbitCenter.z - tzd;

    // nb: currently bypassing this check, it's needed for TTL only
    float d = 1.f;// dx * forward.x + dy * forward.y + dz * forward.z;

    if (d >= 0.f) {
        // Safe to move fully
        lc_mount_set_view_transform_quat_pos(
            &cam.mount, cmt->orientation,
            lc_v3f{
                cmt->position.x + moveLateral.x + moveFB.x,
                cmt->position.y + moveLateral.y + moveFB.y,
                cmt->position.z + moveLateral.z + moveFB.z
            });
        _orbitCenter = {
            _orbitCenter.x + moveLateral.x,
            _orbitCenter.y + moveLateral.y,
            _orbitCenter.z + moveLateral.z
        };
    }
    else {
        // Lateral only
        lc_mount_set_view_transform_quat_pos(
            &cam.mount, cmt->orientation,
            lc_v3f{
                cmt->position.x + moveLateral.x,
                cmt->position.y + moveLateral.y,
                cmt->position.z + moveLateral.z
            });
        _orbitCenter = {
            _orbitCenter.x + moveLateral.x,
            _orbitCenter.y + moveLateral.y,
            _orbitCenter.z + moveLateral.z
        };
    }
}

void Gesture::_applyCrane(lc_camera& cam, lc_v2f delta) {
    const lc_rigid_transform* cmt = &cam.mount.transform;
    lc_v3f right = lc_rt_right(cmt);
    lc_v3f up = lc_rt_up(cmt);

    // Crane: move in view plane (lateral + vertical), keeping orientation
    lc_v3f moveLateral = {
        right.x * (-delta.x * _settings.craneSpeed),
        right.y * (-delta.x * _settings.craneSpeed),
        right.z * (-delta.x * _settings.craneSpeed)
    };
    lc_v3f moveVertical = {
        up.x * (delta.y * _settings.craneSpeed),
        up.y * (delta.y * _settings.craneSpeed),
        up.z * (delta.y * _settings.craneSpeed)
    };

    lc_mount_set_view_transform_quat_pos(
        &cam.mount, cmt->orientation,
        lc_v3f{
            cmt->position.x + moveLateral.x + moveVertical.x,
            cmt->position.y + moveLateral.y + moveVertical.y,
            cmt->position.z + moveLateral.z + moveVertical.z
        });
    _orbitCenter = {
        _orbitCenter.x + moveLateral.x + moveVertical.x,
        _orbitCenter.y + moveLateral.y + moveVertical.y,
        _orbitCenter.z + moveLateral.z + moveVertical.z
    };
}

void Gesture::_applyOrbit(lc_camera& cam, lc_v2f delta) {
    const lc_rigid_transform* cmt = &cam.mount.transform;

    // Distance to orbit center
    float dx = cmt->position.x - _orbitCenter.x;
    float dy = cmt->position.y - _orbitCenter.y;
    float dz = cmt->position.z - _orbitCenter.z;
    float dist = std::sqrt(dx*dx + dy*dy + dz*dz);

    // Current spherical angles
    float theta = std::atan2(dx, dz); // azimuth
    float phi = std::asin(detail::clamp(-dy / dist, -1.f, 1.f)); // elevation

    // Apply deltas
    theta += delta.x * _settings.orbitSpeed;
    phi -= delta.y * _settings.orbitSpeed * 0.25f;
    phi = detail::clamp(phi, -1.5f, 1.5f); // prevent pole flipping

    // Convert back to cartesian
    float newX = std::sin(theta) * std::cos(phi) * dist;
    float newY = -std::sin(phi) * dist;
    float newZ = std::cos(theta) * std::cos(phi) * dist;

    lc_v3f newPos = {
        _orbitCenter.x + newX,
        _orbitCenter.y + newY,
        _orbitCenter.z + newZ
    };

    lc_mount_look_at(&cam.mount, newPos, _orbitCenter, lc_v3f{0, 1, 0});
}

void Gesture::_applyPanTilt(lc_camera& cam, lc_v2f delta) {
    const lc_rigid_transform* cmt = &cam.mount.transform;

    // Pan/tilt: rotate orbit center around camera position
    float dx = _orbitCenter.x - cmt->position.x;
    float dy = _orbitCenter.y - cmt->position.y;
    float dz = _orbitCenter.z - cmt->position.z;
    float dist = std::sqrt(dx*dx + dy*dy + dz*dz);

    float theta = std::atan2(dx, dz);
    float phi = std::asin(detail::clamp(-dy / dist, -1.f, 1.f));

    float angleX = delta.x * _settings.panTiltSpeed;
    float angleY = delta.y * _settings.panTiltSpeed * 0.25f;

    theta += angleX;
    phi -= angleY;
    phi = detail::clamp(phi, -1.5f, 1.5f);

    float newX = std::sin(theta) * std::cos(phi) * dist;
    float newY = -std::sin(phi) * dist;
    float newZ = std::cos(theta) * std::cos(phi) * dist;

    _orbitCenter = {
        cmt->position.x + newX,
        cmt->position.y + newY,
        cmt->position.z + newZ
    };

    lc_mount_look_at(&cam.mount, cmt->position, _orbitCenter, lc_v3f{0, 1, 0});
}

void Gesture::_applyWASDMouseLook(lc_camera& cam, lc_v2f delta) {
    const lc_rigid_transform* cmt = &cam.mount.transform;
    lc_v3f right = lc_rt_right(cmt);
    lc_v3f forward = lc_rt_forward(cmt);

    float speed = 10.f;
    lc_v3f moveLateral = {
        right.x * delta.x * speed,
        0.f,
        right.z * delta.x * speed
    };
    lc_v3f moveFB = {
        forward.x * delta.y * speed,
        0.f,
        forward.z * delta.y * speed
    };

    lc_mount_set_view_transform_quat_pos(
        &cam.mount, cmt->orientation,
        lc_v3f{
            cmt->position.x + moveLateral.x + moveFB.x,
            cmt->position.y,
            cmt->position.z + moveLateral.z + moveFB.z
        });
}

} // namespace lc
