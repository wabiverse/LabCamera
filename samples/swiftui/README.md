# LabCamera SwiftUI orbit sample

A SwiftUI app whose gestures drive LabCamera's C interaction controller: drag
to orbit, pinch to dolly, tap to retarget the orbit centre. The camera recipe is
the same as `samples/orbit`; the surface is the C API because Swift can wrap the
plain C header without C++ interoperability.

Requires macOS 14 (`MagnifyGesture`, `SpatialTapGesture`) and a Metal-capable
Mac.

    cd samples/swiftui
    swift run

The sample depends on the repository through a local SwiftPM path, so it fetches
nothing and needs no credentials.
