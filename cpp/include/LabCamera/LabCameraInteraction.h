/*------------------------------------------------------------------------------
    Copyright (c) 2024 Nick Porcino, All rights reserved.
    License is MIT: http://opensource.org/licenses/MIT

    LabCameraInteraction — A modern C++ interaction model for LabCamera.

    This module replaces the legacy lc_interaction C API with a class-based
    design.  The core lc_camera data structures (lc_mount, lc_optics,
    lc_sensor, lc_aperture) remain the source of truth for camera state.

    Architecture:

    - ViewportConfig: viewport dimensions and parameterization
    - Constraint: a modular condition the camera must satisfy
    - ConstraintModel: composes constraints according to the current mode
    - Gesture: a single interaction cycle (Begin → Continue → End) that
               remembers its initial camera state
    - InteractionController: the top-level class; creates gestures, applies
                             constraints iteratively, and commits updates

    Usage:

        // Create one controller per camera (or per input source)
        InteractionController controller;
        controller.setViewPort({1920, 1080});
        controller.setWorldUpConstraint({0, 1, 0});

        // Start a gesture
        auto gesture = controller.beginGesture(camera, InteractionMode::Dolly);

        // Feed deltas (spatial for joystick/WASD, screen-space for TTL)
        gesture->update(camera, lc_v2f{dx, dy});

        // Finish
        gesture->end(camera);

    This design allows the legacy C API to remain on the classpath while
    clients migrate incrementally.
 */

#ifndef LAB_CAMERA_INTERACTION_H
#define LAB_CAMERA_INTERACTION_H

#include "LabCamera/LabCamera.h"
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace lc {

// ============================================================================
// Viewport configuration
// ============================================================================

/// Describes the viewport into which the camera renders, and provides
/// screen-space parameterization for zero-centered camera model.
struct ViewportConfig {
    lc_v2f size;   // viewport dimensions in pixels (width, height)

    ViewportConfig() : size{0, 0} {}
    ViewportConfig(float w, float h) : size{w, h} {}

    void setSize(float w, float h) { size.x = w; size.y = h; }
    void setSize(lc_v2f s) { size = s; }

    // Normalized device coordinates from screen pixel position
    lc_v2f toNDC(lc_v2f pixel) const {
        return {
            2.f * (pixel.x - 0.f) / size.x - 1.f,
            1.f - 2.f * (pixel.y - 0.f) / size.y
        };
    }
};

// ============================================================================
// Interaction modes
// ============================================================================

/// Camera movement modes supported by the interaction system.
/// Each mode composes a different set of constraints.
enum class InteractionMode {
    Crane,            // move camera in view plane, keep hit point under cursor
    Dolly,            // move camera forward/backward, keep hit point under cursor
    Orbit,            // orbit around a center point (turntable-style)
    PanTilt,          // pan and tilt camera orientation around orbit center
    WASDMouseLook     // joystick/WASD-style free movement with mouselook
};

// ============================================================================
// Constraints
// ============================================================================

/// Forward declaration
class ConstraintModel;

/// A constraint represents a condition that the camera must satisfy during
/// interaction. Constraints are applied iteratively until all are satisfied
/// or deviation is minimized.
///
/// Constraint types:
/// - WorldUp: "this is up" — constrains the camera's up vector
/// - OrbitCenter: "I am looking at that" — constrains camera to face a point
/// - LookAtPoint: "this point in space must be on the ray from camera through
///                the view plane" — for TTL dragging and orbit centering
class Constraint {
public:
    virtual ~Constraint() = default;

    /// Apply this constraint to the camera. Modifies camera mount and returns
    /// a measure of how well the constraint is satisfied (smaller = better).
    virtual float apply(lc_camera& cam) = 0;

    /// Get the constraint type name (for debugging)
    virtual const char* name() const = 0;

    /// Clone this constraint (for copying into a model)
    virtual std::unique_ptr<Constraint> clone() const = 0;
};

/// Constrains the camera's world-up vector.
class WorldUpConstraint : public Constraint {
    lc_v3f _up;
public:
    explicit WorldUpConstraint(lc_v3f up) : _up{up} {}
    float apply(lc_camera& cam) override;
    const char* name() const override { return "WorldUp"; }
    std::unique_ptr<Constraint> clone() const override {
        return std::make_unique<WorldUpConstraint>(_up);
    }
    void setUp(lc_v3f u) { _up = u; }
    lc_v3f getUp() const { return _up; }
};

/// Constrains the camera to look at a specific point in world space.
class OrbitCenterConstraint : public Constraint {
    lc_v3f _center;
public:
    explicit OrbitCenterConstraint(lc_v3f center) : _center{center} {}
    float apply(lc_camera& cam) override;
    const char* name() const override { return "OrbitCenter"; }
    std::unique_ptr<Constraint> clone() const override {
        return std::make_unique<OrbitCenterConstraint>(_center);
    }
    void setCenter(lc_v3f c) { _center = c; }
    lc_v3f getCenter() const { return _center; }
};

/// Constrains a world-space point to remain on the ray from the camera
/// through the current mouse/screen position. Used for TTL dragging and
/// constrained interactions.
class ScreenPointConstraint : public Constraint {
    lc_v3f _targetPoint;   // world-space point to keep under cursor
    lc_v2f _screenPos;     // desired screen position for the target point
    ViewportConfig _vp;    // current viewport configuration
public:
    ScreenPointConstraint(lc_v3f targetPoint, lc_v2f screenPos,
                          ViewportConfig vp)
        : _targetPoint{targetPoint}, _screenPos{screenPos}, _vp{vp} {}
    float apply(lc_camera& cam) override;
    const char* name() const override { return "ScreenPoint"; }
    std::unique_ptr<Constraint> clone() const override {
        return std::make_unique<ScreenPointConstraint>(_targetPoint, _screenPos, _vp);
    }
    void setTargetPoint(lc_v3f p) { _targetPoint = p; }
    void setScreenPos(lc_v2f s) { _screenPos = s; }
};

// ============================================================================
// Constraint Model
// ============================================================================

/// Composes a set of constraints and applies them iteratively to solve
/// for a camera configuration that satisfies all active constraints.
class ConstraintModel {
public:
    /// Add a constraint to the model
    void addConstraint(std::unique_ptr<Constraint> c);

    /// Remove a constraint by name
    void removeConstraint(const char* name);

    /// Remove all constraints
    void clear();

    /// Apply all constraints iteratively until convergence or max iterations.
    /// Returns true if converged.
    bool solve(lc_camera& cam, int maxIterations = 20, float epsilon = 0.001f);

    /// Get the number of active constraints
    size_t count() const { return _constraints.size(); }

private:
    std::vector<std::unique_ptr<Constraint>> _constraints;
};

// ============================================================================
// Interaction Settings
// ============================================================================

/// Configurable parameters that affect interaction feel.
struct InteractionSettings {
    // Speed multipliers for different interaction modes
    float orbitSpeed    = 0.5f;
    float panTiltSpeed  = 0.25f;
    float dollySpeed    = 0.02f;   // logarithmic feel factor
    float craneSpeed    = 20.0f;   // screen-space to world-space scale

    // Dead zone / buffer for joystick-like inputs
    float inputBuffer   = 4.0f;

    // Maximum number of constraint solver iterations
    int maxConstraintIterations = 20;
    float constraintEpsilon = 0.001f;
};

// ============================================================================
// Gesture
// ============================================================================

class InteractionController;

/// Encapsulates a single interaction cycle: Begin → Continue → End.
/// Remembers initial camera state and initial conditions.
class Gesture {
public:
    Gesture();

    /// Initialize the gesture with the current camera state.
    /// Called by InteractionController::beginGesture.
    void init(lc_camera& cam, ViewportConfig vp, InteractionMode mode,
              const InteractionSettings& settings);

    /// Begin phase — capture initial conditions (mouse pos, camera state, etc.)
    void begin(lc_camera& cam, lc_v2f screenPos, lc_v2f viewport);

    /// Update phase — apply interaction deltas or screen positions.
    /// For screen-space (TTL) modes, `screenPos` is the current cursor position.
    /// For spatial modes, `spatialDelta` is the joystick/WASD delta.
    void update(lc_camera& cam, lc_v2f screenPos);

    /// End phase — finalize the gesture state.
    void end(lc_camera& cam);

    /// Get the current mode
    InteractionMode getMode() const { return _mode; }

    /// Check if the gesture has been initialized
    bool isInitialized() const { return _initialized; }

    /// Get the orbit center set during begin()
    lc_v3f getOrbitCenter() const { return _orbitCenter; }

    /// Get the initial focus point (for TTL modes)
    lc_v3f getInitialFocusPoint() const { return _initialFocusPoint; }

private:
    void _setupConstraints(InteractionMode mode);
    void _applyDolly(lc_camera& cam, lc_v2f delta);
    void _applyCrane(lc_camera& cam, lc_v2f delta);
    void _applyOrbit(lc_camera& cam, lc_v2f delta);
    void _applyPanTilt(lc_camera& cam, lc_v2f delta);
    void _applyWASDMouseLook(lc_camera& cam, lc_v2f delta);

    ViewportConfig _viewport;
    InteractionMode _mode = InteractionMode::Dolly;
    InteractionSettings _settings;

    // State captured at begin
    bool _initialized = false;
    lc_v3f _initialCameraPosition;
    lc_quatf _initialCameraOrientation;
    lc_v3f _orbitCenter;
    lc_v3f _initialFocusPoint;
    lc_v2f _initMousePos;
    lc_v2f _prevMousePos;

    // Constraint solver for this gesture
    ConstraintModel _constraintModel;

    friend class InteractionController;
};

// ============================================================================
// Interaction Controller
// ============================================================================

/// The main entry point for the new interaction system.
/// One controller per camera/input source. Creates gestures and manages
/// constraints.
class InteractionController {
public:
    InteractionController();

    // --- Viewport ---
    void setViewport(float w, float h) { _viewport.setSize(w, h); }
    void setViewport(lc_v2f s) { _viewport.setSize(s); }
    ViewportConfig getViewport() const { return _viewport; }

    // --- Constraints ---
    void setWorldUpConstraint(lc_v3f up);
    void setOrbitCenterConstraint(lc_v3f center);
    lc_v3f getWorldUp() const { return _worldUp; }
    lc_v3f getOrbitCenter() const { return _orbitCenter; }

    // --- Settings ---
    void setSettings(const InteractionSettings& s) { _settings = s; }
    InteractionSettings& getSettings() { return _settings; }
    const InteractionSettings& getSettings() const { return _settings; }

    void setSpeeds(float orbitSpeed, float panTiltSpeed,
                   float craneSpeed, float dollySpeed) {
        _settings.orbitSpeed = orbitSpeed;
        _settings.panTiltSpeed = panTiltSpeed;
        _settings.craneSpeed = craneSpeed;
        _settings.dollySpeed = dollySpeed;
    }

    // --- Gesture Lifecycle ---

    /// Create a new gesture for the given camera and mode.
    /// The gesture remembers the initial camera state.
    std::unique_ptr<Gesture> beginGesture(lc_camera& cam, InteractionMode mode);

    /// Create a constrained gesture (TTL) that tracks a world-space hit point.
    /// The hit point will be kept under the cursor during interaction.
    std::unique_ptr<Gesture> beginConstrainedGesture(
        lc_camera& cam, InteractionMode mode, lc_v3f hitPoint);

private:
    ViewportConfig _viewport;
    InteractionSettings _settings;
    lc_v3f _worldUp = {0, 1, 0};
    lc_v3f _orbitCenter = {0, 0, 0};
};

} // namespace lc

#endif // LAB_CAMERA_INTERACTION_H
