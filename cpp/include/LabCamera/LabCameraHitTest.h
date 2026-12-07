/*------------------------------------------------------------------------------
    LabCameraHitTest — Default hit tester for the LabCamera interaction system.

    Hit tests against two planes in order, returning the closest intersection:

    1. Ground plane: Y=0 (intersects the origin, normal is {0, 1, 0})
    2. View plane: camera-facing plane at the camera's focus distance
       (typically the orbit center distance along the camera forward axis)

    From the user's perspective, clicks in the near field feel like dragging
    the ground; in the middle and far distance it feels like dragging objects
    in the scene at an intuitive distance.
 */

#ifndef LAB_CAMERA_HIT_TEST_H
#define LAB_CAMERA_HIT_TEST_H

#include "LabCamera/LabCamera.h"

namespace lc {

/// Result of a hit test.
struct HitResult {
    bool     hit       = false;
    lc_v3f   point     = {0, 0, 0};
    float    distance  = 1.f / 0.f;   // infinity

    bool isCloserThan(const HitResult& other) const {
        return distance < other.distance;
    }
};

/// Default hit tester for interaction controllers.
/// Tests a screen position against two planes and returns the closest hit.
class DefaultHitTester {
public:
    /// Pick a comfortable interaction-anchor point for orbit / tumble
    /// gestures. This is NOT a ground-plane hit test — it tests two
    /// heuristic planes and returns whichever is closer to the camera:
    ///
    ///   1. Ground plane (Y = 0).
    ///   2. A camera-facing plane through the world origin at roughly the
    ///      orbit-center distance.
    ///
    /// The intent is interaction feel: near-field clicks behave as if the
    /// user grabbed the ground, mid/far clicks behave as if they grabbed
    /// an object floating at orbit distance, so a turntable tumble pivots
    /// around something natural.
    ///
    /// If you actually want a ground-plane hit (e.g., for placing
    /// waypoints on Y = 0), call `testPlane(cam, screenPos, viewport,
    /// {0,0,0}, {0,1,0})` directly — `test()` will *frequently* return
    /// the view-plane hit instead from a typical elevated orbit camera,
    /// because that plane is closer to the eye.
    ///
    /// @param cam        the camera providing the view/projection geometry
    /// @param screenPos  screen-space position (pixels, origin at top-left of viewport)
    /// @param viewport   viewport dimensions
    ///
    /// @return a HitResult with the closer of the two intersection points
    ///         and its distance from the camera
    HitResult test(const lc_camera* cam, lc_v2f screenPos, lc_v2f viewport);

    /// Test against a specific plane.
    ///
    /// @param cam        the camera providing the ray origin and direction
    /// @param screenPos  screen-space position
    /// @param viewport   viewport dimensions
    /// @param planePoint a point on the plane
    /// @param planeNormal the plane normal
    ///
    /// @return HitResult for this single plane
    HitResult testPlane(const lc_camera* cam, lc_v2f screenPos,
                        lc_v2f viewport, lc_v3f planePoint, lc_v3f planeNormal);
};

} // namespace lc

#endif // LAB_CAMERA_HIT_TEST_H
