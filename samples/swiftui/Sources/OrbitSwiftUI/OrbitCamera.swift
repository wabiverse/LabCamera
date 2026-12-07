// OrbitCamera.swift — the same camera recipe as samples/orbit, in Swift.
//
// The recipe is the one samples/orbit and the LabGL tron showcase use: a
// world-up constraint, an orbit-centre constraint, and a gesture that is
// begun, continued and ended through LabCamera's interaction controller.
//
// The C++ sample speaks lc::InteractionController because it is C++; the Swift
// sample speaks the lc_i_* C surface because Swift can consume the plain C
// header without C++ interoperability. The camera recipe is the same: world-up
// constraint, orbit-centre constraint, begin / update / end. The C++ controller
// is also impractical from Swift for a second reason: beginGesture returns
// std::unique_ptr<Gesture>, which Swift cannot hold.
//
// The C API's arcball is the mode this sample uses. It reads pointer position
// as sphere geometry, so a drag of 100 px on an 800 px viewport turns the
// camera 20.5 degrees and the distance to the orbit centre is untouched. The
// alternative, lc_i_ModeTurnTableOrbit, reads the pointer as a joystick with a
// four-unit dead zone in world units; it suits tron's hundred-unit scene, not a
// view whose drags are in points. The LabGL port measured the difference on a
// 170-point element with a 0.15-unit subject: the same 100 px drag was 36
// degrees through the arcball and 0.3 degrees through turntable orbit. The C++
// sample uses lc::InteractionMode::Orbit for that hundred-unit scene; the
// numbers there are in its opening comment. This sample's subject is the C++
// sample's 2-unit cubes, so the arcball's screen-geometry numbers apply.
//
// Gestures, and what each one reaches in the API:
//
//   drag        -> lc_i_begin_interaction / lc_i_ttl_interaction(lc_i_ModeArcball)
//   pinch       -> proportional distance scaling, because the C dolly treats a
//                  pixel as a world unit and a pinch has no pixel delta
//   tap         -> object pick with lc_camera_get_ray_from_pixel, then
//                  lc_camera_hit_test on the ground plane as the fallback, then
//                  lc_pose_looking_at + lc_transition_begin for a 500 ms pan.
//                  A click that travels under 3 points is treated as a tap by
//                  ContentView; it is not a second gesture competing with the
//                  zero-distance drag.
//
// The tap's pan uses the C surface over the same lc::TransitionController the
// C++ sample uses, rather than a second Swift interpolation. The renderer calls
// lc_transition_update once per frame with its own dt; a drag or pinch finishes
// the pan before taking the camera over.
//
// There is no two-finger pan. The C API has lc_i_ModePanTilt, but it takes a
// joystick-style delta; SwiftUI surfaces a two-finger drag as scroll, and this
// sample does not compose a pan it cannot teach. A single click retargets
// rather than a double tap because no other tap action competes with it.
//
// SwiftUI reports gesture locations in points. LabCamera speaks device pixels,
// so ContentView multiplies both the pointer and the viewport by displayScale
// before they reach this type. For the arcball the factor cancels because the
// pointer and viewport are both scaled, but the API is defined in pixels and a
// future mode need not normalize, so the conversion belongs here rather than in
// an assumption. Predicted end locations are deliberately ignored: the arcball
// is geometric, so following the predicted endpoint would jump the camera ahead
// of the finger and snap back when the real endpoint arrived.

import Combine
import Foundation
import LabCamera
import LabCameraCxx
import simd

final class OrbitCamera: ObservableObject {
    /// Three 2-unit cubes on a 10-unit grid, matching samples/orbit.
    static let cubeCenters: [SIMD3<Float>] = [
        SIMD3<Float>(-3, 1, 0),
        SIMD3<Float>( 0, 1, 0),
        SIMD3<Float>( 3, 1, 0)
    ]
    static let pickRadius: Float = 1.35
    static let minDistance: Float = 2.5
    static let maxDistance: Float = 40

    private(set) var camera: lc_camera
    private(set) var target: SIMD3<Float>
    private(set) var selectedCube: Int? = 1

    private var distance: Float
    private let interaction: OpaquePointer?
    private let transition: OpaquePointer?
    private var token: InteractionToken = 0
    private var phase: lc_i_Phase = lc_i_PhaseNone

    init() {
        var cam = lc_camera.defaultCamera
        cam.optics.focal_length.mm = 35
        cam.optics.znear = 0.1
        cam.optics.zfar = 100
        cam.optics.focus_distance.m = 15

        let eye = SIMD3<Float>(8, 6, 12)
        let centre = SIMD3<Float>(0, 1, 0)
        lc_mount_look_at(&cam.mount, lc_v3f(eye), lc_v3f(centre), lc_v3f(0, 1, 0))

        self.camera = cam
        self.target = centre
        self.distance = simd_length(eye - centre)

        let controller = lc_i_create_interactive_controller()
        self.interaction = controller
        self.transition = lc_transition_create()
        if let controller {
            lc_i_set_world_up_constraint(controller, lc_v3f(0, 1, 0))
            lc_i_set_orbit_center_constraint(controller, lc_v3f(centre))
        }
    }

    deinit {
        if let interaction {
            lc_i_free_interactive_controller(interaction)
        }
        if let transition {
            lc_transition_free(transition)
        }
    }

    /// Advance the C transition controller by one frame. The renderer owns the
    /// clock; this type never reads one.
    func advance(_ dt: Float) {
        guard let transition, lc_transition_active(transition) else { return }
        _ = lc_transition_update(transition, &camera, dt)
    }

    // MARK: - Interaction phases

    func begin(at point: lc_v2f, viewport: lc_v2f) {
        if let transition {
            lc_transition_finish(transition, &camera)
        }
        guard let interaction else { return }
        if token != 0 {
            end(at: point)
        }
        token = lc_i_begin_interaction(interaction, viewport)
        phase = lc_i_PhaseStart
        apply(phase: lc_i_PhaseStart, at: point)
    }

    func update(at point: lc_v2f) {
        guard token != 0 else { return }
        phase = lc_i_PhaseContinue
        apply(phase: lc_i_PhaseContinue, at: point)
    }

    func end(at point: lc_v2f) {
        guard let interaction, token != 0 else { return }
        phase = lc_i_PhaseFinish
        apply(phase: lc_i_PhaseFinish, at: point)
        lc_i_end_interaction(interaction, token)
        token = 0
        phase = lc_i_PhaseNone
    }

    private func apply(phase: lc_i_Phase, at point: lc_v2f) {
        guard let interaction, token != 0 else { return }
        var cam = camera
        lc_i_ttl_interaction(interaction, &cam, token, phase, lc_i_ModeArcball,
                             point, lc_radians(0), 1.0 / 60.0)
        camera = cam
    }

    // MARK: - Zoom

    /// A pinch is a ratio, not a pixel delta, so the eye is moved along the line
    /// to the target by a proportion of the current distance. Bounded in world
    /// units to match the subject: the C++ sample uses the same 2.5-unit floor.
    func zoom(by factor: Float) {
        guard factor.isFinite, factor > 0 else { return }
        if let transition {
            lc_transition_finish(transition, &camera)
        }
        let eye = camera.mount.transform.position.simd
        let fromTarget = eye - target
        let current = simd_length(fromTarget)
        guard current > 1e-4 else { return }

        let next = min(max(distance / factor, Self.minDistance), Self.maxDistance)
        distance = next
        let newEye = target + fromTarget * (next / current)
        lc_mount_look_at(&camera.mount, lc_v3f(newEye), lc_v3f(target), lc_v3f(0, 1, 0))
    }

    // MARK: - Retarget

    /// A tap first asks the cubes; a miss asks LabCamera's plane hit test. This
    /// is the C counterpart of the C++ sample's DefaultHitTester fallback.
    func retarget(at pixel: lc_v2f, viewport: lc_v2f) {
        var cam = camera
        let ray = lc_camera_get_ray_from_pixel(&cam, pixel, lc_v2f(x: 0, y: 0), viewport)
        let origin = ray.pos.simd
        let direction = simd_normalize(ray.dir.simd)

        var bestIndex: Int?
        var bestT = Float.greatestFiniteMagnitude
        for (index, centre) in Self.cubeCenters.enumerated() {
            let oc = origin - centre
            let b = simd_dot(oc, direction)
            let c = simd_dot(oc, oc) - Self.pickRadius * Self.pickRadius
            let discriminant = b * b - c
            if discriminant < 0 { continue }
            let t = -b - sqrt(discriminant)
            if t > 0 && t < bestT {
                bestT = t
                bestIndex = index
            }
        }

        if let bestIndex {
            selectedCube = bestIndex
            setTarget(Self.cubeCenters[bestIndex])
            return
        }

        let hit = lc_camera_hit_test(&cam, pixel, viewport, lc_v3f(0, 0, 0), lc_v3f(0, 1, 0))
        if hit.hit {
            selectedCube = nil
            setTarget(hit.point.simd)
        }
    }

    private func setTarget(_ point: SIMD3<Float>) {
        target = point
        if let interaction {
            lc_i_set_orbit_center_constraint(interaction, lc_v3f(point))
        }
        let eye = camera.mount.transform.position.simd
        let d = simd_length(eye - point)
        if d > 0.01 {
            distance = d
        }

        guard let transition else {
            lc_mount_look_at(&camera.mount, lc_v3f(eye), lc_v3f(point), lc_v3f(0, 1, 0))
            return
        }

        // The same lc::TransitionController the C++ sample uses, reached
        // through the C surface. The eye is fixed, so this is a 500 ms pan.
        let pose = lc_pose_looking_at(lc_v3f(eye), lc_v3f(point), lc_v3f(0, 1, 0))
        lc_transition_begin(transition, &camera, pose.position, pose.orientation,
                            0.5, lc_ease_in_out)
    }

    // MARK: - Matrices

    /// The pair the renderer consumes each frame. lc_m44f is already
    /// column-major; the .simd conversion is the same flattening the C++ sample
    /// calls toFloat16, and the renderer handles Metal's z-in-[0,1] separately.
    func matrices(aspect: Float) -> (projection: simd_float4x4, view: simd_float4x4) {
        var cam = camera
        let projection = lc_camera_perspective(&cam, aspect).simd
        let view = lc_mount_gl_view_transform(&cam.mount).simd
        return (projection, view)
    }
}
