// swift-tools-version: 5.9
import PackageDescription

let package = Package(
    name: "LabCameraSwiftUIOrbit",
    platforms: [
        .macOS(.v14)
    ],
    products: [
        .executable(name: "orbit-swiftui", targets: ["OrbitSwiftUI"])
    ],
    dependencies: [
        // Name the local package explicitly: without it SwiftPM derives the
        // identity from the checkout directory, so the same manifest would
        // break in a clone whose folder is not called LabCamera.
        .package(name: "LabCamera", path: "../..")
    ],
    targets: [
        .executableTarget(
            name: "OrbitSwiftUI",
            dependencies: [
                .product(name: "LabCamera", package: "LabCamera"),
                .product(name: "LabCameraCxx", package: "LabCamera")
            ],
            path: "Sources/OrbitSwiftUI",
            swiftSettings: [
                .interoperabilityMode(.Cxx)
            ]
        )
    ]
)
