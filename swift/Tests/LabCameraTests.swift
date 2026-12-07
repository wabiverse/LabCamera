import Testing
import LabCamera
import LabCameraCxx
import simd

@Test func cameraDefaults() async throws {
    let camera = lc_camera.defaultCamera
    #expect(camera.optics.focal_length.mm > 0)
    #expect(camera.optics.focal_length.asMeters.m == camera.optics.focal_length.mm * 0.001)
}

@Test func simdVectorConversions() async throws {
    let simdVec = SIMD3<Float>(1.0, 2.0, 3.0)
    let lcVec = lc_v3f(simdVec)
    
    #expect(lcVec.x == 1.0)
    #expect(lcVec.y == 2.0)
    #expect(lcVec.z == 3.0)
    #expect(lcVec.simd == simdVec)
}

@Test func unitConversions() async throws {
    let distance = lc_meters(2.5)
    #expect(distance.asMillimeters.mm == 2500.0)
    
    let angle = lc_degrees(180.0)
    #expect(abs(angle.asRadians.rad - Float.pi) < 0.0001)
}

// MARK: - Orthographic

/// A camera at the origin looking down negative z
private func lookingDownZ() -> lc_camera {
    var camera = lc_camera.defaultCamera
    camera.optics.znear = 0.1
    camera.optics.zfar = 100
    lc_mount_look_at(&camera.mount, lc_v3f(0, 0, 0), lc_v3f(0, 0, -1), lc_v3f(0, 1, 0))
    return camera
}

private func ndc(_ matrix: lc_m44f, _ point: SIMD3<Float>) -> SIMD3<Float> {
    let m = matrix
    let x = m.x.x * point.x + m.y.x * point.y + m.z.x * point.z + m.w.x
    let y = m.x.y * point.x + m.y.y * point.y + m.z.y * point.z + m.w.y
    let z = m.x.z * point.x + m.y.z * point.y + m.z.z * point.z + m.w.z
    let w = m.x.w * point.x + m.y.w * point.y + m.z.w * point.z + m.w.w
    return SIMD3<Float>(x, y, z) / w
}

@Test func orthographicKeepsSizeAtAnyDepth() async throws {
    var camera = lookingDownZ()
    camera.projection = lc_projection_orthographic
    camera.ortho_height = lc_meters(4)

    let matrix = camera.projectionMatrix(aspect: 2)
    let near = ndc(matrix, SIMD3<Float>(4, 2, -1))
    let far = ndc(matrix, SIMD3<Float>(4, 2, -50))

    #expect(abs(near.x - 1) < 1e-5)
    #expect(abs(near.y - 1) < 1e-5)
    #expect(abs(far.x - near.x) < 1e-5)
    #expect(abs(far.y - near.y) < 1e-5)
}

@Test func orthographicDepthSpansNearToFar() async throws {
    var camera = lookingDownZ()
    camera.projection = lc_projection_orthographic

    let matrix = camera.orthographicMatrix(aspect: 1)
    #expect(abs(ndc(matrix, SIMD3<Float>(0, 0, -0.1)).z + 1) < 1e-5)
    #expect(abs(ndc(matrix, SIMD3<Float>(0, 0, -100)).z - 1) < 1e-4)
}

@Test func orthographicHeightMatchesPerspectiveFraming() async throws {
    var camera = lookingDownZ()
    let distance: Float = 10
    let edge = SIMD3<Float>(0, 0.5 * camera.orthographicHeight(at: distance).m, -distance)
    let seen = ndc(camera.perspectiveMatrix(aspect: 1.5), edge)

    camera.setProjection(lc_projection_orthographic, framingDistance: distance)
    let flat = ndc(camera.projectionMatrix(aspect: 1.5), edge)

    #expect(camera.isOrthographic)
    #expect(abs(seen.y - 1) < 1e-4)
    #expect(abs(flat.y - 1) < 1e-4)
}

@Test func orthographicRaysRunParallel() async throws {
    var camera = lookingDownZ()
    camera.projection = lc_projection_orthographic
    camera.ortho_height = lc_meters(2)

    let size = lc_v2f(200, 100)
    let corner = camera.rayFromPixel(lc_v2f(0, 0), viewportOrigin: lc_v2f(0, 0), viewportSize: size)
    let center = camera.rayFromPixel(lc_v2f(100, 50), viewportOrigin: lc_v2f(0, 0), viewportSize: size)

    #expect(simd_length(corner.dir.simd - center.dir.simd) < 1e-4)
    #expect(simd_length(corner.pos.simd - center.pos.simd) > 0.5)
}

@Test func pixelSizeFollowsProjection() async throws {
    var camera = lookingDownZ()
    let distance: Float = 8
    let perspective = camera.pixelSize(at: distance, viewportHeight: 100)

    camera.setProjection(lc_projection_orthographic, framingDistance: distance)

    #expect(abs(camera.pixelSize(at: distance, viewportHeight: 100) - perspective) < 1e-5)
    #expect(abs(camera.pixelSize(at: 1, viewportHeight: 100) - perspective) < 1e-5)
}
