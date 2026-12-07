import SwiftUI
import MetalKit

struct MetalView: NSViewRepresentable {
    let camera: OrbitCamera

    func makeCoordinator() -> Coordinator {
        Coordinator(camera: camera)
    }

    func makeNSView(context: Context) -> MTKView {
        let view = MTKView(frame: .zero, device: context.coordinator.device)
        view.delegate = context.coordinator.renderer
        view.colorPixelFormat = .bgra8Unorm
        view.depthStencilPixelFormat = .depth32Float
        view.clearColor = MTLClearColor(red: 0.07, green: 0.08, blue: 0.10, alpha: 1)
        view.clearDepth = 1
        view.isPaused = false
        view.enableSetNeedsDisplay = false
        view.preferredFramesPerSecond = 60
        return view
    }

    func updateNSView(_ nsView: MTKView, context: Context) {
        context.coordinator.renderer.camera = camera
    }

    final class Coordinator {
        let device: MTLDevice
        let renderer: MetalRenderer

        init(camera: OrbitCamera) {
            guard let device = MTLCreateSystemDefaultDevice(),
                  let renderer = MetalRenderer(device: device, camera: camera) else {
                fatalError("could not create the Metal renderer")
            }
            self.device = device
            self.renderer = renderer
        }
    }
}
