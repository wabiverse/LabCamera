// MetalRenderer.swift — the smallest honest consumer of LabCamera's two
// matrices. The projection and view go to the vertex shader as they come out of
// LabCamera; the one conversion that is Metal's rather than LabCamera's is the
// depth range, handled in metalProjection below.

import Foundation
import MetalKit
import QuartzCore
import simd

private struct OrbitVertex {
    var position: SIMD4<Float>
    var normal: SIMD4<Float>
}

private struct FrameUniforms {
    var view: simd_float4x4
    var projection: simd_float4x4
    var lightDir: SIMD4<Float>
}

private struct ObjectUniforms {
    var model: simd_float4x4
    var tint: SIMD4<Float>
}

final class MetalRenderer: NSObject, MTKViewDelegate {
    let device: MTLDevice
    private let commandQueue: MTLCommandQueue
    private let pipeline: MTLRenderPipelineState
    private let depthState: MTLDepthStencilState
    private let cubeBuffer: MTLBuffer
    private let gridBuffer: MTLBuffer
    private let cubeVertexCount: Int
    private let gridVertexCount: Int
    private var lastTime: CFTimeInterval = 0

    var camera: OrbitCamera

    init?(device: MTLDevice, camera: OrbitCamera) {
        guard let queue = device.makeCommandQueue() else { return nil }

        let library: MTLLibrary
        do {
            library = try device.makeLibrary(source: Self.shaderSource, options: nil)
        } catch {
            print("Metal shader compile failed: \(error)")
            return nil
        }

        guard let vertexFunction = library.makeFunction(name: "vertex_main"),
              let fragmentFunction = library.makeFunction(name: "fragment_main") else {
            return nil
        }

        let vertexDescriptor = MTLVertexDescriptor()
        vertexDescriptor.attributes[0].format = .float4
        vertexDescriptor.attributes[0].offset = 0
        vertexDescriptor.attributes[0].bufferIndex = 0
        vertexDescriptor.attributes[1].format = .float4
        vertexDescriptor.attributes[1].offset = MemoryLayout<SIMD4<Float>>.stride
        vertexDescriptor.attributes[1].bufferIndex = 0
        vertexDescriptor.layouts[0].stride = MemoryLayout<OrbitVertex>.stride
        vertexDescriptor.layouts[0].stepFunction = .perVertex

        let pipelineDescriptor = MTLRenderPipelineDescriptor()
        pipelineDescriptor.vertexFunction = vertexFunction
        pipelineDescriptor.fragmentFunction = fragmentFunction
        pipelineDescriptor.vertexDescriptor = vertexDescriptor
        pipelineDescriptor.colorAttachments[0].pixelFormat = .bgra8Unorm
        pipelineDescriptor.depthAttachmentPixelFormat = .depth32Float

        guard let pipeline = try? device.makeRenderPipelineState(descriptor: pipelineDescriptor) else {
            return nil
        }

        let depthDescriptor = MTLDepthStencilDescriptor()
        depthDescriptor.depthCompareFunction = .less
        depthDescriptor.isDepthWriteEnabled = true
        guard let depthState = device.makeDepthStencilState(descriptor: depthDescriptor) else {
            return nil
        }

        let cube = Self.makeCube()
        let grid = Self.makeGrid(halfExtent: 10)
        guard let cubeBuffer = device.makeBuffer(bytes: cube,
                                                 length: cube.count * MemoryLayout<OrbitVertex>.stride,
                                                 options: .storageModeShared),
              let gridBuffer = device.makeBuffer(bytes: grid,
                                                 length: grid.count * MemoryLayout<OrbitVertex>.stride,
                                                 options: .storageModeShared) else {
            return nil
        }

        self.device = device
        self.commandQueue = queue
        self.pipeline = pipeline
        self.depthState = depthState
        self.cubeBuffer = cubeBuffer
        self.gridBuffer = gridBuffer
        self.cubeVertexCount = cube.count
        self.gridVertexCount = grid.count
        self.camera = camera
    }

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) {}

    func draw(in view: MTKView) {
        guard let pass = view.currentRenderPassDescriptor,
              let drawable = view.currentDrawable,
              let commandBuffer = commandQueue.makeCommandBuffer(),
              let encoder = commandBuffer.makeRenderCommandEncoder(descriptor: pass) else {
            return
        }

        let now = CACurrentMediaTime()
        let dt = lastTime > 0 ? Float(min(now - lastTime, 0.1)) : 1.0 / 60.0
        lastTime = now
        camera.advance(dt)

        let size = view.drawableSize
        let aspect = Float(size.width / max(size.height, 1))
        let matrices = camera.matrices(aspect: aspect)

        var frame = FrameUniforms(
            view: matrices.view,
            projection: metalProjection(matrices.projection),
            lightDir: SIMD4<Float>(simd_normalize(SIMD3<Float>(0.4, 0.8, 0.5)), 0)
        )

        encoder.setRenderPipelineState(pipeline)
        encoder.setDepthStencilState(depthState)
        encoder.setCullMode(.none)
        encoder.setVertexBytes(&frame, length: MemoryLayout<FrameUniforms>.stride, index: 1)
        encoder.setFragmentBytes(&frame, length: MemoryLayout<FrameUniforms>.stride, index: 1)

        var grid = ObjectUniforms(model: matrix_identity_float4x4,
                                  tint: SIMD4<Float>(0.30, 0.34, 0.38, 1))
        encoder.setVertexBuffer(gridBuffer, offset: 0, index: 0)
        encoder.setVertexBytes(&grid, length: MemoryLayout<ObjectUniforms>.stride, index: 2)
        encoder.drawPrimitives(type: .line, vertexStart: 0, vertexCount: gridVertexCount)

        encoder.setVertexBuffer(cubeBuffer, offset: 0, index: 0)
        for (index, centre) in OrbitCamera.cubeCenters.enumerated() {
            let tint: SIMD4<Float> = index == camera.selectedCube
                ? SIMD4<Float>(1.0, 0.70, 0.30, 1)
                : SIMD4<Float>(0.82, 0.84, 0.90, 1)
            var object = ObjectUniforms(model: translation(centre), tint: tint)
            encoder.setVertexBytes(&object, length: MemoryLayout<ObjectUniforms>.stride, index: 2)
            encoder.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: cubeVertexCount)
        }

        encoder.endEncoding()
        commandBuffer.present(drawable)
        commandBuffer.commit()
    }

    // MARK: - Metal's depth convention

    /// LabCamera's projection is OpenGL-shaped: clip z runs from -1 to 1. Metal
    /// clips z to 0...1. This matrix maps z' = 0.5 z + 0.5 w, so the near plane
    /// lands on 0 and the far plane on 1. Without it the near half of the scene
    /// is clipped away and the grid can vanish at some camera angles.
    private func metalProjection(_ projection: simd_float4x4) -> simd_float4x4 {
        let depthRemap = simd_float4x4(columns: (
            SIMD4<Float>(1, 0, 0, 0),
            SIMD4<Float>(0, 1, 0, 0),
            SIMD4<Float>(0, 0, 0.5, 0),
            SIMD4<Float>(0, 0, 0.5, 1)
        ))
        return depthRemap * projection
    }

    private func translation(_ t: SIMD3<Float>) -> simd_float4x4 {
        var matrix = matrix_identity_float4x4
        matrix.columns.3 = SIMD4<Float>(t, 1)
        return matrix
    }

    // MARK: - Geometry

    private static func vertex(_ position: SIMD3<Float>, _ normal: SIMD3<Float>) -> OrbitVertex {
        OrbitVertex(position: SIMD4<Float>(position, 1),
                    normal: SIMD4<Float>(normal, 0))
    }

    private static func addQuad(_ out: inout [OrbitVertex],
                                _ a: SIMD3<Float>, _ b: SIMD3<Float>,
                                _ c: SIMD3<Float>, _ d: SIMD3<Float>,
                                _ normal: SIMD3<Float>) {
        out.append(vertex(a, normal))
        out.append(vertex(b, normal))
        out.append(vertex(c, normal))
        out.append(vertex(a, normal))
        out.append(vertex(c, normal))
        out.append(vertex(d, normal))
    }

    private static func makeCube() -> [OrbitVertex] {
        var out: [OrbitVertex] = []
        let p: (Float, Float, Float) -> SIMD3<Float> = { SIMD3<Float>($0, $1, $2) }

        addQuad(&out, p(-1, -1,  1), p( 1, -1,  1), p( 1,  1,  1), p(-1,  1,  1), p( 0,  0,  1))
        addQuad(&out, p( 1, -1, -1), p(-1, -1, -1), p(-1,  1, -1), p( 1,  1, -1), p( 0,  0, -1))
        addQuad(&out, p( 1, -1,  1), p( 1, -1, -1), p( 1,  1, -1), p( 1,  1,  1), p( 1,  0,  0))
        addQuad(&out, p(-1, -1, -1), p(-1, -1,  1), p(-1,  1,  1), p(-1,  1, -1), p(-1,  0,  0))
        addQuad(&out, p(-1,  1,  1), p( 1,  1,  1), p( 1,  1, -1), p(-1,  1, -1), p( 0,  1,  0))
        addQuad(&out, p(-1, -1, -1), p( 1, -1, -1), p( 1, -1,  1), p(-1, -1,  1), p( 0, -1,  0))
        return out
    }

    private static func makeGrid(halfExtent: Int) -> [OrbitVertex] {
        var out: [OrbitVertex] = []
        let up = SIMD3<Float>(0, 1, 0)
        for i in -halfExtent...halfExtent {
            let x = Float(i)
            out.append(vertex(SIMD3<Float>(x, 0, Float(-halfExtent)), up))
            out.append(vertex(SIMD3<Float>(x, 0, Float( halfExtent)), up))
            out.append(vertex(SIMD3<Float>(Float(-halfExtent), 0, x), up))
            out.append(vertex(SIMD3<Float>(Float( halfExtent), 0, x), up))
        }
        return out
    }

    private static let shaderSource = """
    #include <metal_stdlib>
    using namespace metal;

    struct FrameUniforms {
        float4x4 view;
        float4x4 projection;
        float4 lightDir;
    };

    struct ObjectUniforms {
        float4x4 model;
        float4 tint;
    };

    struct VertexIn {
        float4 position [[attribute(0)]];
        float4 normal   [[attribute(1)]];
    };

    struct VertexOut {
        float4 position [[position]];
        float3 normal;
        float3 color;
    };

    vertex VertexOut vertex_main(VertexIn in [[stage_in]],
                                 constant FrameUniforms& frame [[buffer(1)]],
                                 constant ObjectUniforms& object [[buffer(2)]]) {
        float4 world = object.model * in.position;
        VertexOut out;
        out.position = frame.projection * frame.view * world;
        out.normal = (object.model * float4(in.normal.xyz, 0.0)).xyz;
        out.color = object.tint.xyz;
        return out;
    }

    fragment float4 fragment_main(VertexOut in [[stage_in]],
                                  constant FrameUniforms& frame [[buffer(1)]]) {
        float lambert = max(dot(normalize(in.normal), normalize(frame.lightDir.xyz)), 0.0);
        return float4(in.color * (0.25 + 0.75 * lambert), 1.0);
    }
    """
}
