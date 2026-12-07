// swift-tools-version: 5.9
import PackageDescription

let package = Package(
    name: "LabCamera",
    platforms: [
        .macOS(.v10_15),
        .iOS(.v13),
        .tvOS(.v13),
        .visionOS(.v1)
    ],
    products: [
        .library(
            name: "LabCameraCxx",
            targets: ["LabCameraCxx"]
        ),
        .library(
            name: "LabCamera",
            targets: ["LabCamera"]
        )
    ],
    targets: [
        // Target for C/C++ files
        .target(
            name: "LabCameraCxx",
            path: "cpp",
            sources: [
                "LabCamera.cpp",
                "LabCameraAnimation.cpp",
                "LabCameraAnimationC.cpp",
                "LabCameraHitTest.cpp",
                "LabCameraInteraction.cpp"
            ],
            publicHeadersPath: "include",
            cxxSettings: [
                .headerSearchPath("include"),
                .headerSearchPath("include/LabCamera")
            ]
        ),

        // High-level Swift wrapper target
        .target(
            name: "LabCamera",
            dependencies: ["LabCameraCxx"],
            path: "swift/LabCamera",
            swiftSettings: [
                .interoperabilityMode(.Cxx)
            ]
        ),

        .testTarget(
            name: "LabCameraTests",
            dependencies: ["LabCamera"],
            path: "swift/Tests",
            swiftSettings: [.interoperabilityMode(.Cxx)]
        )
    ],
    cxxLanguageStandard: .cxx17
)