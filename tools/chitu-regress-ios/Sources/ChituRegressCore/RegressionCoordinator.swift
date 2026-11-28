// SPDX-License-Identifier: GPL-3.0-or-later
// High-level test orchestration and JSON/Markdown file export for iOS, iPadOS, and macOS.

import Foundation

@MainActor
public final class RegressionCoordinator: ObservableObject {
    @Published public var isRunning = false
    @Published public var readOnlyKr = false
    @Published public var includeBleKrInAll = true
    @Published public var latestReport = RegressionReport()
    @Published public var logLines: [String] = []
    @Published public var exportMarkdownURL: URL?
    @Published public var exportJSONURL: URL?

    public let gamepad: GamepadManager
    private let krClient = KrBleClient()

    public init(gamepad: GamepadManager) {
        self.gamepad = gamepad
        krClient.setLogHandler { [weak self] msg in
            Task { @MainActor in
                self?.appendLog("[BLE] \(msg)")
            }
        }
    }

    public func appendLog(_ text: String) {
        let ts = Self.shortTime()
        logLines.append("[\(ts)] \(text)")
        if logLines.count > 200 {
            logLines.removeFirst(logLines.count - 200)
        }
    }

    public func runAll() async {
        guard !isRunning else { return }
        isRunning = true
        defer { isRunning = false }

        var report = RegressionReport()
        appendLog("Starting Apple platform full regression...")

        let gcSuite = await gamepad.runAutomatedSuite()
        report.addSuite(gcSuite)
        appendLog("GCController suite finished: \(gcSuite.passed) pass / \(gcSuite.failed) fail / \(gcSuite.skipped) skip")

        if includeBleKrInAll {
            let krSuite = await krClient.runKrSuite(readOnly: readOnlyKr)
            report.addSuite(krSuite)
            appendLog("BLE kr suite finished: \(krSuite.passed) pass / \(krSuite.failed) fail / \(krSuite.skipped) skip")
        }

        latestReport = report
        regenerateExportFiles()
    }

    public func runGamepadOnly() async {
        guard !isRunning else { return }
        isRunning = true
        defer { isRunning = false }

        var report = RegressionReport()
        appendLog("Running GCController / CoreHaptics / IMU suite...")
        let gcSuite = await gamepad.runAutomatedSuite()
        report.addSuite(gcSuite)
        appendLog("GCController suite: \(gcSuite.passed) pass / \(gcSuite.failed) fail / \(gcSuite.skipped) skip")
        latestReport = report
        regenerateExportFiles()
    }

    public func runBleKrOnly() async {
        guard !isRunning else { return }
        isRunning = true
        defer { isRunning = false }

        var report = RegressionReport()
        appendLog("Running CoreBluetooth BLE kr suite (readOnly=\(readOnlyKr))...")
        let krSuite = await krClient.runKrSuite(readOnly: readOnlyKr)
        report.addSuite(krSuite)
        appendLog("BLE kr suite: \(krSuite.passed) pass / \(krSuite.failed) fail / \(krSuite.skipped) skip")
        latestReport = report
        regenerateExportFiles()
    }

    public func regenerateExportFiles() {
        let dir = FileManager.default.temporaryDirectory
        let stamp = Self.filenameTimestamp()
        let mdURL = dir.appendingPathComponent("chitu-regress-ios-\(stamp).md")
        let jsonURL = dir.appendingPathComponent("chitu-regress-ios-\(stamp).json")
        do {
            try latestReport.toMarkdown().write(to: mdURL, atomically: true, encoding: .utf8)
            try latestReport.toJSONString().write(to: jsonURL, atomically: true, encoding: .utf8)
            exportMarkdownURL = mdURL
            exportJSONURL = jsonURL
        } catch {
            appendLog("Export write error: \(error.localizedDescription)")
        }
    }

    private static func shortTime() -> String {
        let fmt = DateFormatter()
        fmt.dateFormat = "HH:mm:ss"
        return fmt.string(from: Date())
    }

    private static func filenameTimestamp() -> String {
        let fmt = DateFormatter()
        fmt.dateFormat = "yyyyMMdd-HHmmss"
        return fmt.string(from: Date())
    }
}
