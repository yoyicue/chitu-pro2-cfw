// SPDX-License-Identifier: GPL-3.0-or-later
// Universal iPhone, iPad, and macOS SwiftUI entry point for chitu-regress-ios.

#if canImport(ChituRegressCore)
import ChituRegressCore
#endif
import SwiftUI

@main
struct ChituRegressApp: App {
    @StateObject private var gamepad: GamepadManager
    @StateObject private var coordinator: RegressionCoordinator
    @StateObject private var mcpServer: McpServer

    init() {
        let gp = GamepadManager()
        let coord = RegressionCoordinator(gamepad: gp)
        _gamepad = StateObject(wrappedValue: gp)
        _coordinator = StateObject(wrappedValue: coord)
        _mcpServer = StateObject(wrappedValue: McpServer(coordinator: coord))
    }

    var body: some Scene {
        WindowGroup {
            RootView(gamepad: gamepad, coordinator: coordinator, mcpServer: mcpServer)
            #if os(macOS)
                .frame(minWidth: 720, minHeight: 560)
            #endif
        }
    }
}
