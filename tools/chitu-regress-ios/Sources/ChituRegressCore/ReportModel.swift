// SPDX-License-Identifier: GPL-3.0-or-later
// Structured JSON & Markdown acceptance report model aligned with tools/chitu-regress.

import Foundation

public enum CheckStatus: String, Codable, Sendable {
    case pass = "PASS"
    case fail = "FAIL"
    case skip = "SKIP"

    public var markdownBadge: String {
        switch self {
        case .pass: return "PASS"
        case .fail: return "**FAIL**"
        case .skip: return "SKIP"
        }
    }
}

public struct CheckResult: Codable, Identifiable, Equatable, Sendable {
    public let id: String
    public let title: String
    public let status: CheckStatus
    public let detail: String
    public let durationMs: UInt64

    enum CodingKeys: String, CodingKey {
        case id
        case title
        case status
        case detail
        case durationMs = "duration_ms"
    }

    public init(id: String, title: String, status: CheckStatus, detail: String, durationMs: UInt64) {
        self.id = id
        self.title = title
        self.status = status
        self.detail = detail
        self.durationMs = durationMs
    }
}

public struct SuiteReport: Codable, Identifiable, Equatable, Sendable {
    public var id: String { "\(suite)-\(transport)" }
    public let suite: String
    public let transport: String
    public private(set) var passed: Int
    public private(set) var failed: Int
    public private(set) var skipped: Int
    public private(set) var durationMs: UInt64
    public private(set) var checks: [CheckResult]

    enum CodingKeys: String, CodingKey {
        case suite
        case transport
        case passed
        case failed
        case skipped
        case durationMs = "duration_ms"
        case checks
    }

    public init(suite: String, transport: String) {
        self.suite = suite
        self.transport = transport
        self.passed = 0
        self.failed = 0
        self.skipped = 0
        self.durationMs = 0
        self.checks = []
    }

    public mutating func append(_ check: CheckResult) {
        switch check.status {
        case .pass: passed += 1
        case .fail: failed += 1
        case .skip: skipped += 1
        }
        durationMs &+= check.durationMs
        checks.append(check)
    }

    public mutating func recordPass(id: String, title: String, detail: String, durationMs: UInt64) {
        append(CheckResult(id: id, title: title, status: .pass, detail: detail, durationMs: durationMs))
    }

    public mutating func recordFail(id: String, title: String, detail: String, durationMs: UInt64) {
        append(CheckResult(id: id, title: title, status: .fail, detail: detail, durationMs: durationMs))
    }

    public mutating func recordSkip(id: String, title: String, detail: String) {
        append(CheckResult(id: id, title: title, status: .skip, detail: detail, durationMs: 0))
    }

    public var allPassed: Bool {
        failed == 0
    }
}

public struct RegressionReport: Codable, Equatable, Sendable {
    public let tool: String
    public let toolVersion: String
    public let generatedAt: String
    public let os: String
    public let arch: String
    public let deviceModel: String
    public let osVersion: String
    public private(set) var suites: [SuiteReport]
    public private(set) var totalPassed: Int
    public private(set) var totalFailed: Int
    public private(set) var totalSkipped: Int

    enum CodingKeys: String, CodingKey {
        case tool
        case toolVersion = "tool_version"
        case generatedAt = "generated_at"
        case os
        case arch
        case deviceModel = "device_model"
        case osVersion = "os_version"
        case suites
        case totalPassed = "total_passed"
        case totalFailed = "total_failed"
        case totalSkipped = "total_skipped"
    }

    public init(
        tool: String = "chitu-regress-ios",
        toolVersion: String = "1.0.0",
        generatedAt: String = Self.iso8601Now(),
        os: String = Self.currentOSName(),
        arch: String = Self.currentArchName(),
        deviceModel: String = Self.currentDeviceModel(),
        osVersion: String = ProcessInfo.processInfo.operatingSystemVersionString
    ) {
        self.tool = tool
        self.toolVersion = toolVersion
        self.generatedAt = generatedAt
        self.os = os
        self.arch = arch
        self.deviceModel = deviceModel
        self.osVersion = osVersion
        self.suites = []
        self.totalPassed = 0
        self.totalFailed = 0
        self.totalSkipped = 0
    }

    public mutating func addSuite(_ suite: SuiteReport) {
        totalPassed += suite.passed
        totalFailed += suite.failed
        totalSkipped += suite.skipped
        suites.append(suite)
    }

    public var allPassed: Bool {
        totalFailed == 0
    }

    public func toJSONString() throws -> String {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        let data = try encoder.encode(self)
        return String(decoding: data, as: UTF8.self)
    }

    public func toMarkdown() -> String {
        var lines: [String] = []
        let overall = allPassed ? "PASS" : "FAIL"
        lines.append("# chitu-pro2-cfw Apple Platform Regression Report")
        lines.append("")
        lines.append("- **Overall Verdict**: `\(overall)`")
        lines.append("- **Generated At**: `\(generatedAt)`")
        lines.append("- **Host Platform**: `\(os)` / `\(arch)`")
        lines.append("- **Device / OS**: `\(deviceModel)` / `\(osVersion)`")
        lines.append("- **Tool**: `\(tool) v\(toolVersion)`")
        lines.append("- **Totals**: \(totalPassed) passed, \(totalFailed) failed, \(totalSkipped) skipped")
        lines.append("")

        for s in suites {
            lines.append("## Suite: `\(s.suite)` (\(s.transport)) — \(s.passed) pass / \(s.failed) fail / \(s.skipped) skip (\(s.durationMs) ms)")
            lines.append("")
            lines.append("| ID | Check | Status | Time (ms) | Detail |")
            lines.append("| --- | --- | :---: | ---: | --- |")
            for c in s.checks {
                let title = c.title.replacingOccurrences(of: "|", with: "\\|")
                let detail = c.detail
                    .replacingOccurrences(of: "\n", with: " ")
                    .replacingOccurrences(of: "|", with: "\\|")
                lines.append("| `\(c.id)` | \(title) | \(c.status.markdownBadge) | \(c.durationMs) | \(detail) |")
            }
            lines.append("")
        }
        return lines.joined(separator: "\n")
    }

    public static func iso8601Now() -> String {
        let fmt = ISO8601DateFormatter()
        fmt.formatOptions = [.withInternetDateTime, .withFractionalSeconds]
        return fmt.string(from: Date())
    }

    public static func currentOSName() -> String {
        #if os(iOS)
        return "ios"
        #elseif os(macOS)
        return "macos"
        #else
        return "apple"
        #endif
    }

    public static func currentArchName() -> String {
        #if arch(arm64)
        return "arm64"
        #elseif arch(x86_64)
        return "x86_64"
        #else
        return "unknown"
        #endif
    }

    public static func currentDeviceModel() -> String {
        var sysinfo = utsname()
        uname(&sysinfo)
        let mirror = Mirror(reflecting: sysinfo.machine)
        let chars = mirror.children.compactMap { elem -> Character? in
            guard let v = elem.value as? Int8, v != 0 else { return nil }
            return Character(UnicodeScalar(UInt8(v)))
        }
        return String(chars)
    }
}
