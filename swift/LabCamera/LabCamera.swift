import LabCameraCxx
import CxxStdlib
import simd

// MARK: - lc_v2f <-> SIMD2<Float>

extension lc_v2f {
    public init(_ x: Float, _ y: Float) {
        self.init(x: x, y: y)
    }

    public init(_ simd: SIMD2<Float>) {
        self.init(x: simd.x, y: simd.y)
    }

    public var simd: SIMD2<Float> {
        SIMD2<Float>(x, y)
    }
}

// MARK: - lc_v3f <-> SIMD3<Float>

extension lc_v3f {
    public init(_ x: Float, _ y: Float, _ z: Float) {
        self.init(x: x, y: y, z: z)
    }

    public init(_ simd: SIMD3<Float>) {
        self.init(x: simd.x, y: simd.y, z: simd.z)
    }

    public var simd: SIMD3<Float> {
        SIMD3<Float>(x, y, z)
    }
}

// MARK: - lc_v4f <-> SIMD4<Float>

extension lc_v4f {
    public init(_ x: Float, _ y: Float, _ z: Float, _ w: Float) {
        self.init(x: x, y: y, z: z, w: w)
    }

    public init(_ simd: SIMD4<Float>) {
        self.init(x: simd.x, y: simd.y, z: simd.z, w: simd.w)
    }

    public var simd: SIMD4<Float> {
        SIMD4<Float>(x, y, z, w)
    }
}

// MARK: - lc_quatf <-> simd_quatf

extension lc_quatf {
    public init(_ x: Float, _ y: Float, _ z: Float, _ w: Float) {
        self.init(x: x, y: y, z: z, w: w)
    }

    public init(_ quat: simd_quatf) {
        // simd_quatf vector representation is (x, y, z, w)
        self.init(x: quat.vector.x, y: quat.vector.y, z: quat.vector.z, w: quat.vector.w)
    }

    public static var identity: lc_quatf {
        lc_quatf(x: 0, y: 0, z: 0, w: 1)
    }

    public var simd: simd_quatf {
        simd_quatf(vector: SIMD4<Float>(x, y, z, w))
    }
}

// MARK: - lc_m44f <-> simd_float4x4

extension lc_m44f {
    public init(_ x: lc_v4f, _ y: lc_v4f, _ z: lc_v4f, _ w: lc_v4f) {
        self.init(x: x, y: y, z: z, w: w)
    }

    /// Construct directly from simd_float4x4 (column-major)
    public init(_ matrix: simd_float4x4) {
        self.init(
            x: lc_v4f(matrix.columns.0),
            y: lc_v4f(matrix.columns.1),
            z: lc_v4f(matrix.columns.2),
            w: lc_v4f(matrix.columns.3)
        )
    }

    public static var identity: lc_m44f {
        lc_m44f(
            x: lc_v4f(1, 0, 0, 0),
            y: lc_v4f(0, 1, 0, 0),
            z: lc_v4f(0, 0, 1, 0),
            w: lc_v4f(0, 0, 0, 1)
        )
    }

    public var simd: simd_float4x4 {
        simd_float4x4(columns: (x.simd, y.simd, z.simd, w.simd))
    }
}


// MARK: - Unit Wrapper Extensions & Conversions

extension lc_meters {
    public init(_ m: Float) {
        self.init(m: m)
    }

    public var asMillimeters: lc_millimeters {
        lc_millimeters(m * 1000.0)
    }
}

extension lc_millimeters {
    public init(_ mm: Float) {
        self.init(mm: mm)
    }

    public var asMeters: lc_meters {
        lc_meters(m: mm * 0.001)
    }
}

extension lc_radians {
    public init(_ rad: Float) {
        self.init(rad: rad)
    }

    public var asDegrees: lc_degrees {
        lc_degrees(deg: rad * 57.2957795131)
    }
}

extension lc_degrees {
    public init(_ deg: Float) {
        self.init(deg: deg)
    }

    public var asRadians: lc_radians {
        lc_radians(rad: deg * 0.01745329251)
    }
}

// MARK: - lc_hit_result Ergonomic Extension

extension lc_hit_result {
    public init(hit: Bool, point: SIMD3<Float>) {
        self.init(hit: hit, point: lc_v3f(point))
    }
}

// MARK: - Ergonomic Extensions for C Camera Types

extension lc_camera {
    /// Constructs a camera initialized with LabCamera defaults
    public static var defaultCamera: lc_camera {
        var cam = lc_camera()
        lc_camera_set_defaults(&cam)
        return cam
    }

    /// Evaluates perspective matrix given an aspect ratio
    public func perspectiveMatrix(aspect: Float) -> lc_m44f {
        var cam = self
        return lc_camera_perspective(&cam, aspect)
    }

    /// Calculates camera view projection matrix
    public func viewProjectionMatrix(aspect: Float) -> lc_m44f {
        var cam = self
        return lc_camera_view_projection(&cam, aspect)
    }

    public func invViewProjectionMatrix(aspect: Float) -> lc_m44f {
        var cam = self
        return lc_camera_inv_view_projection(&cam, aspect)
    }

    /// Whether rays run parallel instead of meeting at the camera
    public var isOrthographic: Bool {
        projection == lc_projection_orthographic
    }

    /// Evaluates orthographic matrix given an aspect ratio
    public func orthographicMatrix(aspect: Float) -> lc_m44f {
        var cam = self
        return lc_camera_orthographic(&cam, aspect)
    }

    /// The matrix of the projection the camera is set to
    public func projectionMatrix(aspect: Float) -> lc_m44f {
        var cam = self
        return lc_camera_projection(&cam, aspect)
    }

    public func invProjectionMatrix(aspect: Float) -> lc_m44f {
        var cam = self
        return lc_camera_inv_projection(&cam, aspect)
    }

    /// The orthographic height framing what the perspective view shows at distance
    public func orthographicHeight(at distance: Float) -> lc_meters {
        var cam = self
        return lc_camera_orthographic_height_at(&cam, distance)
    }

    /// How wide one pixel is at a distance in front of the camera
    public func pixelSize(at distance: Float, viewportHeight: Float) -> Float {
        var cam = self
        return lc_camera_pixel_size_at(&cam, distance, viewportHeight)
    }

    /// Switches projection, an orthographic view keeps what was framed at distance
    public mutating func setProjection(_ projection: lc_projection, framingDistance distance: Float) {
        if projection == lc_projection_orthographic {
            ortho_height = orthographicHeight(at: distance)
        }

        self.projection = projection
    }

    /// Calculates vertical FOV
    public func verticalFOV() -> lc_radians {
        var cam = self
        return lc_camera_vertical_FOV(&cam)
    }

    /// Calculates horizontal FOV
    public func horizontalFOV() -> lc_radians {
        var cam = self
        return lc_camera_horizontal_FOV(&cam)
    }

    // Compute f-stop
    public func fStop() -> Float {
        var cam = self
        return lc_camera_f_stop(&cam)
    }

    // move the camera to frame the bounds
    public mutating func frame(bound1: lc_v3f, bound2: lc_v3f) {
        lc_camera_frame(&self, bound1, bound2)
    }

    /// Fits znear and zfar to the bounds, kept within minNear and maxFar
    public mutating func setClippingPlanes(minNear: Float, maxFar: Float, bound1: lc_v3f, bound2: lc_v3f) {
        lc_camera_set_clipping_planes_within_bounds(&self, minNear, maxFar, bound1, bound2)
    }

    public func distanceToPlane(planePoint: lc_v3f, planeNormal: lc_v3f) -> Float {
        var cam = self
        return lc_camera_distance_to_plane(&cam, planePoint, planeNormal);
    }

    /// Ray cast through viewport pixel coordinate
    public func rayFromPixel(_ pixel: lc_v2f, viewportOrigin: lc_v2f, viewportSize: lc_v2f) -> lc_ray {
        var cam = self
        return lc_camera_get_ray_from_pixel(&cam, pixel, viewportOrigin, viewportSize)
    }

    /// Performs a hit test from a viewport pixel coordinate against a 3D plane
    public func hitTest(mouse: lc_v2f, viewport: lc_v2f, planePoint: lc_v3f, planeNormal: lc_v3f) -> lc_hit_result {
        var cam = self
        return lc_camera_hit_test(&cam, mouse, viewport, planePoint, planeNormal)
    }

    public func projectToViewport(viewportOrigin: lc_v2f, viewportSize: lc_v2f, point: lc_v3f) -> lc_v2f {
        var cam = self
        return lc_camera_project_to_viewport(&cam, viewportOrigin, viewportSize, point);
    }
}

extension lc_mount {
    /// Poses the mount from a world to view matrix
    public mutating func setViewTransform(_ view: lc_m44f) {
        var m = view
        lc_mount_set_view_transform_m44f(&self, &m)
    }

    /// The world to view matrix
    public var viewTransform: lc_m44f {
        var mount = self
        return lc_mount_gl_view_transform(&mount)
    }
}

extension lc_sensor {
    /// The focal length giving this sensor the vertical field of view
    public func focalLength(verticalFOV: lc_radians) -> lc_millimeters {
        var sensor = self
        return lc_sensor_focal_length_from_vertical_FOV(&sensor, verticalFOV)
    }
}

// MARK: - Interaction Type Aliases & Enums

public typealias InteractionToken = UInt64

// MARK: - Phase Helper Function

/// Simplifies interaction phase management for mouse drag/click events.
public func lc_update_phase(currentPhase: lc_i_Phase, buttonClick: Bool) -> lc_i_Phase {
    lc_update_phase(currentPhase, buttonClick)
}

// MARK: - lc_interaction Wrapper Class


/// Managed reference wrapper around `lc_interaction` handling standard lifetime & method calls.
public final class InteractionController {
    @usableFromInline

    /// Active camera being manipulated
    internal var _camera: lc_camera
    public var camera: lc_camera {
        @inlinable get { _camera }
        @inlinable set { _camera = newValue }
    }

    internal var handle: OpaquePointer

public init(camera: lc_camera = .defaultCamera) {
        guard let ptr = lc_i_create_interactive_controller() else {
            fatalError("Failed to allocate lc_interaction controller")
        }
        self.handle = ptr
        self._camera = camera
    }

    deinit {
        lc_i_free_interactive_controller(handle)
    }

    /// World up constraint getter & setter
    public var worldUpConstraint: lc_v3f {
        get { lc_i_world_up_constraint(handle) }
        set { lc_i_set_world_up_constraint(handle, newValue) }
    }

    /// Orbit center constraint getter & setter
    public var orbitCenterConstraint: lc_v3f {
        get { lc_i_orbit_center_constraint(handle) }
        set { lc_i_set_orbit_center_constraint(handle, newValue) }
    }

    /// Sets interaction orbit and pan/tilt speed multipliers
    public func setSpeed(orbit: Float, panTilt: Float) {
        lc_i_set_speed(handle, orbit, panTilt)
    }

    /// Begins an interaction session for a given viewport size.
    public func beginInteraction(viewportSize: lc_v2f) -> InteractionToken {
        lc_i_begin_interaction(handle, viewportSize)
    }

    /// Ends an interaction session associated with the provided token.
    public func endInteraction(token: InteractionToken) {
        lc_i_end_interaction(handle, token)
    }

    /// Synchronizes constraints and epoch to another interaction controller.
    public func syncConstraints(from other: InteractionController) {
        lc_i_sync_constraints(handle, other.handle)
    }

    /// Explicitly updates roll on the target camera.
    public func setRoll(token: InteractionToken, roll: lc_radians) {
        lc_i_set_roll(handle, &camera, token, roll)
    }

    public func singleStickInteraction(
        token: InteractionToken,
        mode: lc_i_Mode,
        delta: lc_v2f,
        rollHint: lc_radians,
        dt: Float
    ) {
        lc_i_single_stick_interaction(handle, &camera, token, mode, delta, rollHint, dt)
    }

    public func dualStickInteraction(
        token: InteractionToken,
        mode: lc_i_Mode,
        posDelta: lc_v3f,
        rotationDelta: lc_v3f,
        rollHint: lc_radians,
        dt: Float
    ) {
        lc_i_dual_stick_interaction(
            handle, &camera, token, mode, posDelta, rotationDelta, rollHint, dt
        )
    }

    public func ttlInteraction(
        token: InteractionToken,
        phase: lc_i_Phase,
        mode: lc_i_Mode,
        mousePos: lc_v2f,
        rollHint: lc_radians,
        dt: Float
    ) {
        lc_i_ttl_interaction(
            handle, &camera, token, phase, mode, mousePos, rollHint, dt
        )
    }

    public func constrainedTTLInteraction(
        token: InteractionToken,
        phase: lc_i_Phase,
        mode: lc_i_Mode,
        current: lc_v2f,
        initialHitPoint: lc_v3f,
        rollHint: lc_radians,
        dt: Float
    ) {
        lc_i_constrained_ttl_interaction(
            handle, &camera, token, phase, mode, current, initialHitPoint, rollHint, dt
        )
    }
}

