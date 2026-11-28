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

    init() {
        let gp = GamepadManager()
        _gamepad = StateObject(wrappedValue: gp)
        _coordinator = StateObject(wrappedValue: RegressionCoordinator(gamepad: gp))
    }

    var body: some Scene {
        WindowGroup {
            RootView(gamepad: gamepad, coordinator: coordinator)
            #if os(macOS)
                .frame(minWidth: 720, minHeight: 560)
            #endif
        }
    }
}
