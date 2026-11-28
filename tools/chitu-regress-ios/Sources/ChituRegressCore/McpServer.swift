// SPDX-License-Identifier: GPL-3.0-or-later
// Embedded Network.framework Streamable HTTP MCP server with Bonjour (_chitu-mcp._tcp) discovery.

import Darwin
import Foundation
import Network
#if os(iOS)
import UIKit
#endif

@MainActor
public final class McpServer: ObservableObject {
    public nonisolated static let defaultPort: UInt16 = 8765
    public nonisolated static let bonjourServiceType = "_chitu-mcp._tcp"

    @Published public private(set) var isRunning: Bool = false
    @Published public private(set) var boundPort: UInt16 = defaultPort
    @Published public private(set) var localAddress: String = "127.0.0.1"
    @Published public var requireToken: Bool = true
    @Published public private(set) var authToken: String = McpServer.generateShortToken()
    @Published public private(set) var lastError: String?
    @Published public private(set) var handledRequests: Int = 0
    @Published public private(set) var lastClientActivity: String = "未启动"

    public var endpointURLString: String {
        "http://\(localAddress):\(boundPort)/mcp"
    }

    public var cliHelperCommand: String {
        if requireToken {
            return "python3 tools/chitu-regress-ios/chitu_ios_mcp.py --url \(endpointURLString) --token \(authToken) call get_device_status"
        }
        return "python3 tools/chitu-regress-ios/chitu_ios_mcp.py --url \(endpointURLString) call get_device_status"
    }

    private let coordinator: RegressionCoordinator
    private let netQueue = DispatchQueue(label: "com.chitupro2.regress.mcp")
    private var listener: NWListener?
    private var desiredRunning: Bool = false
    private var desiredPort: UInt16 = defaultPort
    #if os(iOS)
    public let diagnosticAudio: DiagnosticAudioTrack
    #endif

    public init(coordinator: RegressionCoordinator) {
        self.coordinator = coordinator
        #if os(iOS)
        diagnosticAudio = DiagnosticAudioTrack(gamepad: coordinator.gamepad)
        #endif
        self.localAddress = Self.detectPrimaryIPv4()
    }

    public func regenerateToken() {
        authToken = Self.generateShortToken()
    }

    public func refreshNetworkAddress() {
        localAddress = Self.detectPrimaryIPv4()
    }

    public func handleSceneActive() {
        if desiredRunning && !isRunning {
            start(port: desiredPort)
        }
    }

    public func start(port: UInt16 = McpServer.defaultPort) {
        stopInternal(clearDesired: false)
        desiredRunning = true
        desiredPort = port
        lastError = nil
        localAddress = Self.detectPrimaryIPv4()

        do {
            let params = NWParameters.tcp
            params.allowLocalEndpointReuse = true
            let nwPort = NWEndpoint.Port(rawValue: port) ?? .any
            let newListener = try NWListener(using: params, on: nwPort)
            newListener.service = NWListener.Service(
                name: Self.bonjourInstanceName(),
                type: Self.bonjourServiceType
            )

            newListener.stateUpdateHandler = { [weak self, weak newListener] state in
                Task { @MainActor in
                    guard let self, let newListener, self.listener === newListener else { return }
                    switch state {
                    case .ready:
                        self.boundPort = newListener.port?.rawValue ?? port
                        self.localAddress = Self.detectPrimaryIPv4()
                        self.setRunning(true)
                        self.lastClientActivity = "监听中 :\(self.boundPort)"
                        self.coordinator.appendLog("[MCP] Listening at \(self.endpointURLString) (Bonjour \(Self.bonjourServiceType))")
                    case .failed(let err):
                        self.setRunning(false)
                        self.lastError = err.localizedDescription
                        self.lastClientActivity = "启动失败"
                        self.coordinator.appendLog("[MCP] Listener failed: \(err.localizedDescription)")
                    case .cancelled:
                        self.setRunning(false)
                        self.lastClientActivity = "已停止"
                    default:
                        break
                    }
                }
            }

            newListener.newConnectionHandler = { [weak self] conn in
                guard let self else {
                    conn.cancel()
                    return
                }
                self.acceptConnection(conn)
            }

            listener = newListener
            newListener.start(queue: netQueue)
        } catch {
            lastError = error.localizedDescription
            lastClientActivity = "启动异常"
            coordinator.appendLog("[MCP] Failed to create NWListener: \(error.localizedDescription)")
        }
    }

    public func stop() {
        stopInternal(clearDesired: true)
    }

    private func stopInternal(clearDesired: Bool) {
        if clearDesired {
            desiredRunning = false
        }
        listener?.cancel()
        listener = nil
        setRunning(false)
        lastClientActivity = "已停止"
    }

    private func setRunning(_ running: Bool) {
        isRunning = running
        #if os(iOS)
        UIApplication.shared.isIdleTimerDisabled = running
        diagnosticAudio.setServiceRunning(running)
        #endif
    }

    // MARK: - Connection Loop

    nonisolated private func acceptConnection(_ conn: NWConnection) {
        conn.start(queue: netQueue)
        receiveLoop(conn: conn, buffer: Data())
    }

    nonisolated private func sendFinalAndClose(_ conn: NWConnection, data: Data) {
        conn.send(content: data, contentContext: .finalMessage, isComplete: true, completion: .contentProcessed { [weak self] _ in
            guard let self else {
                conn.cancel()
                return
            }
            self.netQueue.asyncAfter(deadline: .now() + 0.15) {
                conn.cancel()
            }
        })
    }

    nonisolated private func receiveLoop(conn: NWConnection, buffer: Data) {
        conn.receive(minimumIncompleteLength: 1, maximumLength: 65_536) { [weak self] data, _, isComplete, error in
            guard let self else {
                conn.cancel()
                return
            }
            var nextBuf = buffer
            if let data, !data.isEmpty {
                nextBuf.append(data)
            }
            switch McpHttpCodec.parseRequest(from: nextBuf) {
            case .complete(let request, _):
                Task {
                    let responseData = await self.handleHttpRequest(request)
                    self.sendFinalAndClose(conn, data: responseData)
                }
            case .invalid(let reason):
                let resp = McpHttpCodec.buildResponse(
                    statusCode: 400,
                    reason: "Bad Request",
                    body: Data("{\"error\":\"\(reason)\"}".utf8)
                )
                self.sendFinalAndClose(conn, data: resp)
            case .incomplete:
                if isComplete || error != nil {
                    conn.cancel()
                } else {
                    self.receiveLoop(conn: conn, buffer: nextBuf)
                }
            }
        }
    }

    private func handleHttpRequest(_ req: McpHttpRequest) async -> Data {
        handledRequests += 1
        lastClientActivity = "\(req.method) \(req.path) (\(Self.shortClock()))"

        if req.method == "OPTIONS" {
            return McpHttpCodec.buildResponse(statusCode: 204, reason: "No Content", body: Data())
        }

        if req.method == "GET" && (req.path == "/health" || req.path == "/") {
            var payload: [String: Any] = [
                "ok": true,
                "server": McpProtocolSchema.serverName,
                "version": McpProtocolSchema.serverVersion,
                "os": RegressionReport.currentOSName(),
                "device_model": RegressionReport.currentDeviceModel(),
                "controller_connected": coordinator.gamepad.snapshot.connected,
                "controller_name": coordinator.gamepad.snapshot.vendorName,
                "auth_required": requireToken,
                "is_running_suite": coordinator.isRunning,
            ]
            #if os(iOS)
            payload["diagnostic_audio_playing"] = diagnosticAudio.isPlaying
            payload["app_in_background"] = UIApplication.shared.applicationState == .background
            #endif
            let body = (try? JSONSerialization.data(withJSONObject: payload, options: [.sortedKeys])) ?? Data("{}".utf8)
            return McpHttpCodec.buildResponse(statusCode: 200, reason: "OK", body: body)
        }

        let expected = requireToken ? authToken : nil
        guard McpHttpCodec.isAuthorized(request: req, expectedToken: expected) else {
            return McpHttpCodec.buildResponse(
                statusCode: 401,
                reason: "Unauthorized",
                body: Data("{\"error\":\"Missing or invalid Bearer token\"}".utf8)
            )
        }

        guard req.path == "/mcp" && req.method == "POST" else {
            return McpHttpCodec.buildResponse(
                statusCode: 404,
                reason: "Not Found",
                body: Data("{\"error\":\"Use POST /mcp or GET /health\"}".utf8)
            )
        }

        let (status, reason, body) = await McpJsonRpcDispatcher.handle(body: req.body) { [weak self] toolName, args in
            guard let self else {
                return McpToolResult(text: "MCP server unavailable", isError: true)
            }
            return await self.executeToolOnMain(name: toolName, args: args)
        }

        return McpHttpCodec.buildResponse(statusCode: status, reason: reason, body: body)
    }

    private func executeToolOnMain(name: String, args: McpArguments) async -> McpToolResult {
        coordinator.appendLog("[MCP] call \(name)")
        switch name {
        case "get_device_status":
            coordinator.gamepad.sampleNow()
            return McpToolResult(text: buildStatusJSON())

        case "refresh_controllers":
            coordinator.gamepad.refreshControllers()
            return McpToolResult(text: buildStatusJSON())

        case "reset_interactive_tracking":
            coordinator.gamepad.resetInteractiveTracking()
            return McpToolResult(text: "{\"ok\":true,\"message\":\"Interactive tracking counters reset.\"}")

        case "play_haptic_pulse":
            guard let locStr = args.string("locality"),
                  let loc = Self.parseLocality(locStr)
            else {
                return McpToolResult(text: "Invalid locality. Expected one of: default, left_grip, right_grip, left_trigger, right_trigger", isError: true)
            }
            let intensity = Float(args.double("intensity") ?? 0.75)
            let sharpness = Float(args.double("sharpness") ?? 0.50)
            let durationMs = args.int("duration_ms") ?? 220
            let clampedMs = max(50, min(2000, durationMs))
            do {
                try coordinator.gamepad.playHapticPulse(
                    locality: loc,
                    intensity: intensity,
                    sharpness: sharpness,
                    durationSeconds: Double(clampedMs) / 1000.0
                )
                return McpToolResult(
                    text: "{\"ok\":true,\"locality\":\"\(loc.rawValue)\",\"intensity\":\(intensity),\"sharpness\":\(sharpness),\"duration_ms\":\(clampedMs)}"
                )
            } catch {
                return McpToolResult(text: "CoreHaptics failed: \(error.localizedDescription)", isError: true)
            }

        case "run_gamepad_suite":
            guard !coordinator.isRunning else {
                return McpToolResult(text: "Another regression suite is currently running; retry shortly.", isError: true)
            }
            await coordinator.runGamepadOnly()
            return McpToolResult(text: coordinator.latestReport.toMarkdown())

        case "run_ble_kr_suite":
            guard !coordinator.isRunning else {
                return McpToolResult(text: "Another regression suite is currently running; retry shortly.", isError: true)
            }
            let prevReadOnly = coordinator.readOnlyKr
            if let ro = args.bool("read_only") {
                coordinator.readOnlyKr = ro
            }
            await coordinator.runBleKrOnly()
            coordinator.readOnlyKr = prevReadOnly
            return McpToolResult(text: coordinator.latestReport.toMarkdown())

        case "run_all_regression":
            guard !coordinator.isRunning else {
                return McpToolResult(text: "Another regression suite is currently running; retry shortly.", isError: true)
            }
            let prevInc = coordinator.includeBleKrInAll
            let prevRO = coordinator.readOnlyKr
            if let inc = args.bool("include_ble_kr") {
                coordinator.includeBleKrInAll = inc
            }
            if let ro = args.bool("read_only_kr") {
                coordinator.readOnlyKr = ro
            }
            await coordinator.runAll()
            coordinator.includeBleKrInAll = prevInc
            coordinator.readOnlyKr = prevRO
            return McpToolResult(text: coordinator.latestReport.toMarkdown())

        case "get_latest_report":
            let fmt = args.string("format")?.lowercased() ?? "markdown"
            if fmt == "json" {
                let json = (try? coordinator.latestReport.toJSONString()) ?? "{}"
                return McpToolResult(text: json)
            }
            return McpToolResult(text: coordinator.latestReport.toMarkdown())

        case "get_logs":
            let limit = max(1, min(200, args.int("limit") ?? 50))
            let tail = coordinator.logLines.suffix(limit).joined(separator: "\n")
            return McpToolResult(text: tail.isEmpty ? "(no logs yet)" : tail)

        default:
            return McpToolResult(text: "Unknown tool: \(name)", isError: true)
        }
    }

    private func buildStatusJSON() -> String {
        let s = coordinator.gamepad.snapshot
        let dict: [String: Any] = [
            "device": [
                "os": RegressionReport.currentOSName(),
                "arch": RegressionReport.currentArchName(),
                "model": RegressionReport.currentDeviceModel(),
                "os_version": ProcessInfo.processInfo.operatingSystemVersionString,
            ],
            "controller": [
                "connected": s.connected,
                "vendor_name": s.vendorName,
                "product_category": s.productCategory,
                "available_controllers": coordinator.gamepad.availableControllers,
                "battery_pct": s.batteryPct as Any,
                "battery_state": s.batteryStateText,
                "has_motion": s.hasMotion,
                "supported_haptics": s.supportedHaptics.map(\.rawValue),
                "polling_hz": (s.pollingHz * 10).rounded() / 10,
                "sticks": [
                    "lx": s.lx,
                    "ly": s.ly,
                    "rx": s.rx,
                    "ry": s.ry,
                    "lt": s.lt,
                    "rt": s.rt,
                    "left_sweep_sectors": s.leftSweep.completedSectors,
                    "right_sweep_sectors": s.rightSweep.completedSectors,
                ],
                "pressed_buttons": s.pressedButtons.sorted(),
                "tested_buttons": s.testedButtons.sorted(),
                "imu": [
                    "gravity": [s.gravity.0, s.gravity.1, s.gravity.2],
                    "gravity_magnitude": s.gravityMagnitude,
                    "rotation_rate": [s.rotationRate.0, s.rotationRate.1, s.rotationRate.2],
                ],
            ],
            "regression_running": coordinator.isRunning,
        ]
        guard let data = try? JSONSerialization.data(withJSONObject: dict, options: [.prettyPrinted, .sortedKeys]) else {
            return "{}"
        }
        return String(decoding: data, as: UTF8.self)
    }

    // MARK: - Helpers

    private static func parseLocality(_ raw: String) -> HapticLocalityKind? {
        switch raw.lowercased() {
        case "default", "all": return .defaultAll
        case "left_grip", "left_handle": return .leftHandle
        case "right_grip", "right_handle": return .rightHandle
        case "left_trigger", "lt": return .leftTrigger
        case "right_trigger", "rt": return .rightTrigger
        default: return nil
        }
    }

    public static func generateShortToken() -> String {
        let chars = Array("23456789abcdefghjkmnpqrstuvwxyz")
        return String((0..<6).map { _ in chars[Int.random(in: 0..<chars.count)] })
    }

    private static func bonjourInstanceName() -> String {
        let model = RegressionReport.currentDeviceModel()
        return "ChituRegress-\(model)"
    }

    private static func shortClock() -> String {
        let fmt = DateFormatter()
        fmt.dateFormat = "HH:mm:ss"
        return fmt.string(from: Date())
    }

    public static func detectPrimaryIPv4() -> String {
        var ifaddr: UnsafeMutablePointer<ifaddrs>?
        guard getifaddrs(&ifaddr) == 0, let first = ifaddr else {
            return "127.0.0.1"
        }
        defer { freeifaddrs(ifaddr) }

        var fallback: String?
        var cursor: UnsafeMutablePointer<ifaddrs>? = first
        while let ptr = cursor {
            let iface = ptr.pointee
            let flags = Int32(iface.ifa_flags)
            let isUp = (flags & IFF_UP) != 0
            let isLoopback = (flags & IFF_LOOPBACK) != 0
            if isUp && !isLoopback, let addr = iface.ifa_addr, addr.pointee.sa_family == UInt8(AF_INET) {
                var host = [CChar](repeating: 0, count: Int(NI_MAXHOST))
                if getnameinfo(addr, socklen_t(addr.pointee.sa_len), &host, socklen_t(host.count), nil, 0, NI_NUMERICHOST) == 0 {
                    let ip = String(cString: host)
                    let name = String(cString: iface.ifa_name)
                    if name == "en0" {
                        return ip
                    }
                    if fallback == nil && (name.hasPrefix("en") || name.hasPrefix("bridge")) {
                        fallback = ip
                    }
                }
            }
            cursor = iface.ifa_next
        }
        return fallback ?? "127.0.0.1"
    }
}
