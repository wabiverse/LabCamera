/*------------------------------------------------------------------------------
    LabCameraHitTest.cpp
 */

#include "LabCamera/LabCameraHitTest.h"

#include <cmath>
#include <cfloat>

namespace lc {

namespace detail {

// Ray-plane intersection.
// A plane is defined by a point and a normal.
// A ray is defined by an origin and a direction.
//
// Plane: (P - planePoint) . normal = 0
// Ray:   origin + t * direction
//
// Substituting: (origin + t*dir - planePoint) . normal = 0
//   => t = (planePoint - origin) . normal / (dir . normal)
static bool intersectRayPlane(lc_v3f rayOrigin, lc_v3f rayDir,
                              lc_v3f planePoint, lc_v3f planeNormal,
                              lc_v3f* outPoint, float* outT)
{
    const float EPSILON = 0.001f;

    float denom = rayDir.x * planeNormal.x +
                  rayDir.y * planeNormal.y +
                  rayDir.z * planeNormal.z;

    // Ray is nearly parallel to the plane
    if (std::abs(denom) < EPSILON) {
        if (outT) *outT = FLT_MAX;
        return false;
    }

    float t = ((planePoint.x - rayOrigin.x) * planeNormal.x +
               (planePoint.y - rayOrigin.y) * planeNormal.y +
               (planePoint.z - rayOrigin.z) * planeNormal.z) / denom;

    // Intersection is behind the ray origin
    if (t < EPSILON) {
        if (outT) *outT = FLT_MAX;
        return false;
    }

    if (outT) {
        *outT = t;
    }
    if (outPoint) {
        *outPoint = {
            rayOrigin.x + t * rayDir.x,
            rayOrigin.y + t * rayDir.y,
            rayOrigin.z + t * rayDir.z
        };
    }
    return true;
}

} // namespace detail

// ============================================================================
// Public API
// ============================================================================

HitResult DefaultHitTester::test(const lc_camera* cam, lc_v2f screenPos, lc_v2f viewport)
{
    HitResult best;

    // Test ground plane (Y = 0)
    HitResult ground = testPlane(cam, screenPos, viewport,
                                  lc_v3f{0, 0, 0}, lc_v3f{0, 1, 0});
    if (ground.hit) best = ground;

    // Test view plane (camera-facing plane at focus/orbit distance)
    // The plane passes through the orbit center and faces the camera
    lc_v3f camPos = cam->mount.transform.position;
    lc_v3f camFwd = {0, 0, 0}; // not needed for plane definition

    // Get the orbit center — we use the camera's forward vector to compute
    // a point at the focus distance. The plane normal is the camera's forward
    // (or -forward depending on convention).
    lc_v3f camDirection = {
        -cam->mount.transform.orientation.x,
        -cam->mount.transform.orientation.y,
        -cam->mount.transform.orientation.z
    };

    // Actually, we need the proper forward. Use the camera API.
    lc_v3f forward = lc_rt_forward(&cam->mount.transform);
    // Camera forward points along the camera's Z axis.
    // The view plane normal should face the camera, i.e., -forward (in
    // left-handed coords, -Z is the look direction).
    lc_v3f planeNormal = { -forward.x, -forward.y, -forward.z };

    // A point on the view plane: camera position + forward * some distance
    // We use the orbit center if it were available, but for a standalone
    // hit test we project forward by a reasonable distance.
    // The caller can use the orbit center, so let's pick a default
    // focus distance based on camera position magnitude or a sensible default.
    float focusDist = 5.f;
    {
        float d = camPos.x * camPos.x + camPos.y * camPos.y + camPos.z * camPos.z;
        if (d > 0.01f) {
            focusDist = std::sqrt(d);
        }
    }
    // Plane passes through a point that is `focusDist` from the camera
    // in the look direction.
    lc_v3f planePoint = {
        camPos.x - forward.x * focusDist,
        camPos.y - forward.y * focusDist,
        camPos.z - forward.z * focusDist
    };

    HitResult viewPlane = testPlane(cam, screenPos, viewport,
                                     planePoint, planeNormal);

    // Return the closest of the two
    if (viewPlane.hit && (viewPlane.isCloserThan(best) || !best.hit)) {
        best = viewPlane;
    }

    return best;
}

HitResult DefaultHitTester::testPlane(const lc_camera* cam, lc_v2f screenPos,
                                       lc_v2f viewport,
                                       lc_v3f planePoint, lc_v3f planeNormal)
{
    HitResult result;

    // Get ray from camera through the screen position
    lc_ray ray = lc_camera_get_ray_from_pixel(cam, screenPos,
                                               lc_v2f{0, 0}, viewport);

    lc_v3f intersection;
    float t = 0.f;
    if (detail::intersectRayPlane(ray.pos, ray.dir,
                                   planePoint, planeNormal,
                                   &intersection, &t)) {
        result.hit = true;
        result.point = intersection;
        result.distance = t;
    }

    return result;
}

} // namespace lc
