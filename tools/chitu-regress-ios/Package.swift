// swift-tools-version: 5.9
// SPDX-License-Identifier: GPL-3.0-or-later

import PackageDescription

let package = Package(
    name: "ChituRegressiOS",
    platforms: [
        .iOS(.v16),
        .macOS(.v14),
    ],
    products: [
        .library(
            name: "ChituRegressCore",
            targets: ["ChituRegressCore"]
        ),
        .executable(
            name: "ChituRegressApp",
            targets: ["ChituRegressApp"]
        ),
    ],
    targets: [
        .target(
            name: "ChituRegressCore",
            path: "Sources/ChituRegressCore",
            resources: [.process("Audio")],
            linkerSettings: [
                .linkedFramework("GameController"),
                .linkedFramework("CoreHaptics"),
                .linkedFramework("CoreBluetooth"),
                .linkedFramework("Network"),
            ]
        ),
        .executableTarget(
            name: "ChituRegressApp",
            dependencies: ["ChituRegressCore"],
            path: "Sources/ChituRegressApp"
        ),
        .testTarget(
            name: "ChituRegressCoreTests",
            dependencies: ["ChituRegressCore"],
            path: "Tests/ChituRegressCoreTests"
        ),
    ]
)
