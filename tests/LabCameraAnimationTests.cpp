// Headless tests for lc::TransitionController.
//
// No window, no GPU, no files: the controller takes dt from the caller, so a
// fixed sequence of updates is the whole environment it needs.

#include <LabCamera/LabCamera.h>
#include <LabCamera/LabCameraAnimation.h>
#include <LabCamera/LabCameraAnimationC.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

int g_failures = 0;

void check(bool condition, const char* expression, int line)
{
    if (!condition) {
        std::printf("FAIL line %d: %s\n", line, expression);
        ++g_failures;
    }
}

#define CHECK(expr) check((expr), #expr, __LINE__)

bool near(float a, float b, float epsilon = 1e-4f)
{
    return std::fabs(a - b) <= epsilon;
}

lc_v3f v3(float x, float y, float z)
{
    return { x, y, z };
}

float dot(lc_v3f a, lc_v3f b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

float length(lc_v3f v)
{
    return std::sqrt(dot(v, v));
}

lc_v3f normalize(lc_v3f v)
{
    const float l = length(v);
    return l > 1e-6f ? v3(v.x / l, v.y / l, v.z / l) : v3(0.f, 0.f, 0.f);
}

float angleDegrees(lc_v3f a, lc_v3f b)
{
    const float d = dot(normalize(a), normalize(b));
    return std::acos(std::max(-1.f, std::min(1.f, d))) * 180.f / 3.14159265358979323846f;
}

lc_camera cameraAt(lc_v3f eye, lc_v3f target)
{
    lc_camera cam;
    lc_camera_set_defaults(&cam);
    lc_mount_look_at(&cam.mount, eye, target, v3(0.f, 1.f, 0.f));
    return cam;
}

lc::Pose poseAt(lc_v3f eye, lc_v3f target)
{
    return lc::poseLookingAt(eye, target, v3(0.f, 1.f, 0.f));
}

void testLinearTransition()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    const lc::Pose target = poseAt(v3(10, 0, 10), v3(0, 0, 0));
    lc::TransitionController transition;

    transition.begin(cam, target, 1.0f, lc::Ease::Linear);
    CHECK(transition.active());
    CHECK(near(transition.progress(), 0.f));
    CHECK(near(transition.from().position.x, 0.f));
    CHECK(near(transition.to().position.x, 10.f));

    CHECK(transition.update(cam, 0.5f) == lc::TransitionStatus::Active);
    CHECK(near(transition.progress(), 0.5f));
    CHECK(near(cam.mount.transform.position.x, 5.f));

    CHECK(transition.update(cam, 0.5f) == lc::TransitionStatus::Completed);
    CHECK(!transition.active());
    CHECK(near(transition.progress(), 1.f));
    CHECK(near(cam.mount.transform.position.x, 10.f));

    // An update after completion is still Completed and does not move again.
    CHECK(transition.update(cam, 1.f) == lc::TransitionStatus::Completed);
    CHECK(near(cam.mount.transform.position.x, 10.f));
}

void testEasing()
{
    auto fractionAt = [](lc::Ease easing, float t) {
        lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
        lc::TransitionController transition;
        transition.begin(cam, poseAt(v3(10, 0, 10), v3(0, 0, 0)), 1.0f, easing);
        transition.update(cam, t);
        return cam.mount.transform.position.x / 10.f;
    };

    CHECK(near(fractionAt(lc::Ease::Linear, 0.25f), 0.25f));
    CHECK(near(fractionAt(lc::Ease::In, 0.25f), 0.0625f));       // t^2
    CHECK(near(fractionAt(lc::Ease::Out, 0.25f), 0.4375f));      // 1 - (1-t)^2
    CHECK(near(fractionAt(lc::Ease::InOut, 0.25f), 0.15625f));   // smoothstep
    CHECK(near(fractionAt(lc::Ease::InOut, 0.5f), 0.5f));
}

void testShortestArc()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));

    // A ten-degree yaw: the view direction is -Z rotated ten degrees about Y.
    const lc::Pose tenDegrees = poseAt(v3(0, 0, 10),
                                      v3(-1.7364818f, 0.f, 0.1519225f));

    // The same orientation represented on the far side of the quaternion
    // sphere. A shortest-arc slerp must still take the 10-degree path.
    lc::Pose farSide = tenDegrees;
    farSide.orientation = {
        -tenDegrees.orientation.x,
        -tenDegrees.orientation.y,
        -tenDegrees.orientation.z,
        -tenDegrees.orientation.w
    };

    lc_mount targetMount{};
    targetMount.transform.orientation = tenDegrees.orientation;
    const lc_v3f startBack = lc_rt_forward(&cam.mount.transform);
    const lc_v3f targetBack = lc_rt_forward(&targetMount.transform);

    lc::TransitionController transition;
    transition.begin(cam, farSide, 1.0f, lc::Ease::Linear);
    transition.update(cam, 0.5f);

    const lc_v3f midBack = lc_rt_forward(&cam.mount.transform);
    CHECK(near(angleDegrees(startBack, midBack), 5.0f, 0.1f));
    CHECK(near(angleDegrees(midBack, targetBack), 5.0f, 0.1f));

    transition.update(cam, 0.5f);
    CHECK(near(angleDegrees(targetBack, lc_rt_forward(&cam.mount.transform)), 0.f, 0.1f));
}

void testZeroAndNegativeDuration()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    const lc::Pose target = poseAt(v3(10, 0, 10), v3(0, 0, 0));
    lc::TransitionController transition;

    transition.begin(cam, target, 0.0f, lc::Ease::InOut);
    CHECK(!transition.active());
    CHECK(near(transition.progress(), 1.f));
    CHECK(near(cam.mount.transform.position.x, 10.f));
    CHECK(transition.update(cam, 0.016f) == lc::TransitionStatus::Completed);

    cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    transition.begin(cam, target, -1.0f, lc::Ease::Linear);
    CHECK(!transition.active());
    CHECK(near(cam.mount.transform.position.x, 10.f));
}

void testNonPositiveDeltaDoesNotMove()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    lc::TransitionController transition;
    transition.begin(cam, poseAt(v3(10, 0, 10), v3(0, 0, 0)), 1.0f, lc::Ease::Linear);

    CHECK(transition.update(cam, -1.0f) == lc::TransitionStatus::Active);
    CHECK(near(transition.progress(), 0.f));
    CHECK(near(cam.mount.transform.position.x, 0.f));

    CHECK(transition.update(cam, 0.0f) == lc::TransitionStatus::Active);
    CHECK(near(cam.mount.transform.position.x, 0.f));
}

void testRetargetStartsFromCurrentPose()
{
    lc_camera cam = cameraAt(v3(2, 0, 10), v3(0, 0, 0));
    const lc::Pose first = poseAt(v3(0, 0, 10), v3(0, 0, 0));
    const lc::Pose second = poseAt(v3(10, 0, 10), v3(0, 0, 0));
    lc::TransitionController transition;

    transition.begin(cam, first, 1.0f, lc::Ease::Linear);
    transition.update(cam, 0.5f);            // x goes 2 -> 1
    CHECK(near(cam.mount.transform.position.x, 1.f));

    transition.begin(cam, second, 1.0f, lc::Ease::Linear);
    CHECK(near(transition.from().position.x, 1.f));  // not the original 2
    transition.update(cam, 0.5f);            // x goes 1 -> 5.5
    CHECK(near(cam.mount.transform.position.x, 5.5f));
}

void testCancelAndFinish()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    const lc::Pose target = poseAt(v3(10, 0, 10), v3(0, 0, 0));
    lc::TransitionController transition;

    transition.begin(cam, target, 1.0f, lc::Ease::Linear);
    transition.update(cam, 0.25f);
    const float beforeCancel = cam.mount.transform.position.x;
    transition.cancel();
    CHECK(!transition.active());
    CHECK(transition.update(cam, 1.0f) == lc::TransitionStatus::Cancelled);
    CHECK(near(cam.mount.transform.position.x, beforeCancel));

    transition.begin(cam, target, 1.0f, lc::Ease::Linear);
    transition.update(cam, 0.25f);
    transition.finish(cam);
    CHECK(!transition.active());
    CHECK(near(transition.progress(), 1.f));
    CHECK(near(cam.mount.transform.position.x, 10.f));
    CHECK(transition.update(cam, 1.0f) == lc::TransitionStatus::Completed);
}

lc::Keyframe keyframeAt(float x, float seconds, float holdSeconds)
{
    lc::Keyframe keyframe;
    keyframe.pose = poseAt(v3(x, 0, 10), v3(0, 0, 0));
    keyframe.seconds = seconds;
    keyframe.ease = lc::Ease::Linear;
    keyframe.holdSeconds = holdSeconds;
    return keyframe;
}

void testTourChainsSegments()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    lc::TourController tour;
    tour.setKeyframes({ keyframeAt(10.f, 1.f, 0.f), keyframeAt(20.f, 1.f, 0.f) });
    CHECK(tour.size() == 2);

    tour.start(cam);
    CHECK(tour.active());
    CHECK(near(tour.progress(), 0.f));

    CHECK(tour.update(cam, 1.f) == lc::TransitionStatus::Active);
    CHECK(near(cam.mount.transform.position.x, 10.f));
    CHECK(near(tour.progress(), 0.5f));

    CHECK(tour.update(cam, 1.f) == lc::TransitionStatus::Completed);
    CHECK(!tour.active());
    CHECK(near(cam.mount.transform.position.x, 20.f));
    CHECK(near(tour.progress(), 1.f));
}

void testTourHolds()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    lc::TourController tour;
    tour.setKeyframes({ keyframeAt(10.f, 0.5f, 0.25f), keyframeAt(20.f, 0.5f, 0.f) });
    tour.start(cam);

    tour.update(cam, 0.5f);                  // first segment completes, enters hold
    CHECK(tour.active());
    CHECK(near(cam.mount.transform.position.x, 10.f));
    CHECK(near(tour.progress(), 0.5f));

    tour.update(cam, 0.1f);                  // still holding
    CHECK(tour.active());
    CHECK(near(cam.mount.transform.position.x, 10.f));
    CHECK(near(tour.progress(), 0.5f));

    tour.update(cam, 0.2f);                  // hold finished, second segment starts
    CHECK(tour.active());
    CHECK(near(cam.mount.transform.position.x, 10.f));
    CHECK(near(tour.progress(), 0.5f));

    CHECK(tour.update(cam, 0.5f) == lc::TransitionStatus::Completed);
    CHECK(near(cam.mount.transform.position.x, 20.f));
    CHECK(near(tour.progress(), 1.f));
}

void testTourLoop()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    lc::TourController tour;
    tour.setKeyframes({ keyframeAt(10.f, 1.f, 0.f), keyframeAt(20.f, 1.f, 0.f) });
    tour.loop(true);
    tour.start(cam);

    tour.update(cam, 1.f);                   // first segment
    CHECK(near(cam.mount.transform.position.x, 10.f));
    tour.update(cam, 1.f);                   // second segment, then loop to the first
    CHECK(tour.active());
    CHECK(near(cam.mount.transform.position.x, 20.f));
    CHECK(near(tour.progress(), 0.f));

    tour.update(cam, 1.f);                   // first segment of the next pass
    CHECK(near(cam.mount.transform.position.x, 10.f));
    CHECK(tour.active());
}

void testTourCancelAndRestart()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    lc::TourController tour;
    tour.setKeyframes({ keyframeAt(10.f, 1.f, 0.f), keyframeAt(20.f, 1.f, 0.f) });
    tour.start(cam);

    tour.update(cam, 0.5f);
    CHECK(near(cam.mount.transform.position.x, 5.f));
    const float beforeCancel = cam.mount.transform.position.x;
    tour.cancel(cam);
    CHECK(!tour.active());
    CHECK(tour.status() == lc::TransitionStatus::Cancelled);
    CHECK(near(cam.mount.transform.position.x, beforeCancel));
    tour.update(cam, 1.f);
    CHECK(near(cam.mount.transform.position.x, beforeCancel));

    // Restarting begins at the current pose, not at the original start.
    tour.start(cam);
    tour.update(cam, 0.5f);
    CHECK(near(cam.mount.transform.position.x, 7.5f));
}

void testTourEmpty()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    lc::TourController tour;
    tour.setKeyframes({});
    tour.start(cam);
    CHECK(!tour.active());
    CHECK(tour.status() == lc::TransitionStatus::Completed);
    CHECK(near(tour.progress(), 0.f));
    CHECK(tour.update(cam, 1.f) == lc::TransitionStatus::Completed);
}

void testTourZeroDurationAndHold()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    lc::TourController tour;
    tour.setKeyframes({ keyframeAt(10.f, 0.f, 0.f) });
    tour.start(cam);

    CHECK(tour.active());
    CHECK(near(cam.mount.transform.position.x, 10.f));
    CHECK(tour.update(cam, 0.016f) == lc::TransitionStatus::Completed);
    CHECK(!tour.active());
    CHECK(near(cam.mount.transform.position.x, 10.f));
}

void testCApi()
{
    lc_camera cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    lc_transition* transition = lc_transition_create();
    CHECK(transition != nullptr);

    const lc_pose target = lc_pose_looking_at(v3(10, 0, 10), v3(0, 0, 0), v3(0, 1, 0));
    CHECK(near(target.position.x, 10.f));

    lc_transition_begin(transition, &cam, target.position, target.orientation,
                        1.0f, lc_ease_linear);
    CHECK(lc_transition_active(transition));
    CHECK(near(lc_transition_progress(transition), 0.f));

    CHECK(lc_transition_update(transition, &cam, 0.5f) == lc_transition_status_active);
    CHECK(near(lc_transition_progress(transition), 0.5f));
    CHECK(near(cam.mount.transform.position.x, 5.f));

    CHECK(lc_transition_update(transition, &cam, 0.5f) == lc_transition_status_completed);
    CHECK(!lc_transition_active(transition));
    CHECK(near(cam.mount.transform.position.x, 10.f));

    cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    lc_transition_begin(transition, &cam, target.position, target.orientation,
                        1.0f, lc_ease_linear);
    lc_transition_update(transition, &cam, 0.25f);
    lc_transition_finish(transition, &cam);
    CHECK(near(cam.mount.transform.position.x, 10.f));
    CHECK(lc_transition_update(transition, &cam, 0.f) == lc_transition_status_completed);

    cam = cameraAt(v3(0, 0, 10), v3(0, 0, 0));
    lc_transition_begin(transition, &cam, target.position, target.orientation,
                        1.0f, lc_ease_linear);
    lc_transition_update(transition, &cam, 0.25f);
    const float beforeCancel = cam.mount.transform.position.x;
    lc_transition_cancel(transition);
    CHECK(!lc_transition_active(transition));
    CHECK(near(cam.mount.transform.position.x, beforeCancel));
    CHECK(lc_transition_update(transition, &cam, 1.f) == lc_transition_status_cancelled);

    CHECK(lc_transition_update(nullptr, &cam, 1.f) == lc_transition_status_cancelled);
    CHECK(!lc_transition_active(nullptr));
    CHECK(near(lc_transition_progress(nullptr), 0.f));

    lc_transition_free(transition);
    lc_transition_free(nullptr);
}

void testPoseLookingAt()
{
    const lc_v3f eye = v3(2, 3, 4);
    const lc_v3f target = v3(0, 0, 0);
    const lc::Pose pose = poseAt(eye, target);

    CHECK(near(pose.position.x, eye.x));
    CHECK(near(pose.position.y, eye.y));
    CHECK(near(pose.position.z, eye.z));

    lc_mount mount{};
    mount.transform.position = pose.position;
    mount.transform.orientation = pose.orientation;

    // lc_rt_forward is the mount's +Z, which is the backward axis; the view
    // direction is its negation.
    const lc_v3f viewDirection = {
        -lc_rt_forward(&mount.transform).x,
        -lc_rt_forward(&mount.transform).y,
        -lc_rt_forward(&mount.transform).z
    };
    const lc_v3f wanted = normalize(v3(target.x - eye.x, target.y - eye.y, target.z - eye.z));
    CHECK(near(dot(viewDirection, wanted), 1.f, 1e-4f));
}

} // namespace

int main()
{
    testLinearTransition();
    testEasing();
    testShortestArc();
    testZeroAndNegativeDuration();
    testNonPositiveDeltaDoesNotMove();
    testRetargetStartsFromCurrentPose();
    testCancelAndFinish();
    testTourChainsSegments();
    testTourHolds();
    testTourLoop();
    testTourCancelAndRestart();
    testTourEmpty();
    testTourZeroDurationAndHold();
    testCApi();
    testPoseLookingAt();

    if (g_failures != 0) {
        std::printf("%d animation test(s) failed\n", g_failures);
        return 1;
    }
    std::printf("all LabCamera animation tests passed\n");
    return 0;
}
