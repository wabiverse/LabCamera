## Sample code

```swift
import LabCamera
import simd

// MARK: - Setup Phase

var cam = lc_camera.defaultCamera

// Sensible optics for this scene scale (~100 world units wide)
cam.optics.focal_length.mm = 28.0
cam.optics.znear = 0.5
cam.optics.zfar = 2000.0
cam.optics.focus_distance.m = 80.0

// Initial eye position: elevated, slightly behind centre
var orbitCX: Float = 20.0
if !g_blocks.isEmpty {
    let total = g_blocks.last!.world_x + g_blocks.last!.width * 0.5
    orbitCX = total * 0.5
}

let target = lc_v3f(orbitCX, 0.0, 0.0)
let eye = lc_v3f(orbitCX - 10.0, 45.0, 90.0)
lc_mount_look_at(&cam.mount, eye, target, lc_v3f(0.0, 1.0, 0.0))

//---- Camera interaction setup ----
let controller = InteractionController(camera: cam)
controller.worldUpConstraint = lc_v3f(0.0, 1.0, 0.0)
controller.orbitCenterConstraint = target
// Note: In C API, set_speed configures speed multipliers
controller.setSpeed(orbit: 0.05, panTilt: 0.01)

var iMode = LC_I_MODE_TURNTABLE // Swift enum / C constant for interaction mode

var mouseDown = false
var mouseX: Float = 0.0
var mouseY: Float = 0.0

// Auto-orbit state & gesture variables
var autoOrbit = true
var paused = false
var time: Float = 0.0
let kDt: Float = 1.0 / 60.0

var currentPhase = LC_I_PHASE_INACTIVE
var activeToken: InteractionToken = 0
var gestureHitPoint = target

func modeName(_ mode: lc_i_Mode) -> String {
    switch mode {
    case LC_I_MODE_TURNTABLE: return "TurnTable  [O]"
    case LC_I_MODE_DOLLY:     return "Dolly      [D]"
    case LC_I_MODE_CRANE:     return "Crane      [C]"
    case LC_I_MODE_PAN_TILT:  return "PanTilt    [P]"
    default:                  return "Static"
    }
}

// MARK: - Event Handling

// Key pressed handlers
if ev.key.value == RGFW_keyO { iMode = LC_I_MODE_TURNTABLE }
if ev.key.value == RGFW_keyD { iMode = LC_I_MODE_DOLLY }
if ev.key.value == RGFW_keyC { iMode = LC_I_MODE_CRANE }
if ev.key.value == RGFW_keyP { iMode = LC_I_MODE_PAN_TILT }

// Mouse press handler
if ev.button.value == RGFW_mouseLeft && !mouseDown {
    autoOrbit = false
    mouseDown = true
}

mouseX = Float(ev.mouse.x)
mouseY = Float(ev.mouse.y)


// MARK: - Frame Update Loop

let viewportSize = lc_v2f(Float(fbW), Float(fbH))

if !paused {
    time += kDt
    
    // Auto-orbit logic when idle
    if autoOrbit && !mouseDown {
        let token = controller.beginInteraction(viewportSize: viewportSize)
        controller.singleStickInteraction(
            token: token,
            mode: LC_I_MODE_TURNTABLE,
            delta: lc_v2f(0.01, 0.0),
            rollHint: lc_radians(0.0),
            dt: kDt
        )
        controller.endInteraction(token: token)
    }
    
    updateBoids(kDt)
}

//---- Interactive Gesture Management ----

let previousPhase = currentPhase
currentPhase = lc_update_phase(currentPhase: currentPhase, buttonClick: mouseDown)

let currentMouse = lc_v2f(mouseX, mouseY)

switch (previousPhase, currentPhase) {
case (LC_I_PHASE_INACTIVE, LC_I_PHASE_BEGIN):
    // On Mouse Down: Begin gesture session and calculate hit-test point
    activeToken = controller.beginInteraction(viewportSize: viewportSize)
    
    let hitResult = controller.camera.hitTest(
        mouse: currentMouse,
        viewport: viewportSize,
        planePoint: target,
        planeNormal: lc_v3f(0.0, 1.0, 0.0)
    )
    gestureHitPoint = hitResult.hit ? hitResult.point : target

    controller.constrainedTTLInteraction(
        token: activeToken,
        phase: currentPhase,
        mode: iMode,
        current: currentMouse,
        initialHitPoint: gestureHitPoint,
        rollHint: lc_radians(0.0),
        dt: kDt
    )

case (_, LC_I_PHASE_UPDATE):
    // On Mouse Drag: Update interaction state
    controller.constrainedTTLInteraction(
        token: activeToken,
        phase: currentPhase,
        mode: iMode,
        current: currentMouse,
        initialHitPoint: gestureHitPoint,
        rollHint: lc_radians(0.0),
        dt: kDt
    )

case (_, LC_I_PHASE_END):
    // On Mouse Up: Finalize interaction and clean up token
    controller.constrainedTTLInteraction(
        token: activeToken,
        phase: currentPhase,
        mode: iMode,
        current: currentMouse,
        initialHitPoint: gestureHitPoint,
        rollHint: lc_radians(0.0),
        dt: kDt
    )
    controller.endInteraction(token: activeToken)

default:
    break
}
```