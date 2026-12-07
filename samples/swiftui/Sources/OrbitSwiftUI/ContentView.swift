import SwiftUI
import LabCamera
import LabCameraCxx

struct ContentView: View {
    @StateObject private var camera = OrbitCamera()
    @Environment(\.displayScale) private var displayScale

    @State private var dragging = false
    @State private var lastMagnification: CGFloat = 1

    var body: some View {
        GeometryReader { geometry in
            MetalView(camera: camera)
                .gesture(dragGesture(size: geometry.size))
                .simultaneousGesture(magnifyGesture())
        }
        .frame(minWidth: 640, minHeight: 400)
    }

    // SwiftUI hands gestures points; LabCamera speaks device pixels. Scaling
    // both the pointer and the viewport keeps the arcball's normalized geometry
    // correct and keeps the API's units honest.
    private func pixels(_ point: CGPoint) -> lc_v2f {
        lc_v2f(x: Float(point.x * displayScale),
               y: Float(point.y * displayScale))
    }

    private func viewport(_ size: CGSize) -> lc_v2f {
        lc_v2f(x: Float(size.width * displayScale),
               y: Float(size.height * displayScale))
    }

    private func dragGesture(size: CGSize) -> some Gesture {
        DragGesture(minimumDistance: 0)
            .onChanged { value in
                let vp = viewport(size)
                if !dragging {
                    dragging = true
                    camera.begin(at: pixels(value.startLocation), viewport: vp)
                }
                camera.update(at: pixels(value.location))
            }
            .onEnded { value in
                guard dragging else { return }
                let travelled = hypot(value.translation.width, value.translation.height)
                camera.end(at: pixels(value.location))
                dragging = false

                // A click that did not travel is a tap, not an orbit. Handling
                // it here rather than with a second tap gesture avoids the
                // arbitration between a tap and a zero-distance drag, which
                // otherwise eats the tap on macOS.
                if travelled * displayScale < 3 {
                    camera.retarget(at: pixels(value.location), viewport: viewport(size))
                }
            }
    }

    private func magnifyGesture() -> some Gesture {
        MagnifyGesture(minimumScaleDelta: 0)
            .onChanged { value in
                let magnification = max(value.magnification, 0.01)
                let factor = magnification / max(lastMagnification, 0.01)
                lastMagnification = magnification
                camera.zoom(by: Float(factor))
            }
            .onEnded { _ in
                lastMagnification = 1
            }
    }

}
