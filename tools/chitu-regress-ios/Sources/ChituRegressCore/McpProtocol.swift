// SPDX-License-Identifier: GPL-3.0-or-later
// Streamable HTTP (JSON-RPC 2.0) MCP protocol parser, auth validator, and tool schema definitions.

import Foundation

public struct McpHttpRequest: Equatable, Sendable {
    public let method: String
    public let target: String
    public let path: String
    public let queryItems: [String: String]
    public let headers: [String: String]
    public let body: Data

    public init(
        method: String,
        target: String,
        path: String,
        queryItems: [String: String],
        headers: [String: String],
        body: Data
    ) {
        self.method = method
        self.target = target
        self.path = path
        self.queryItems = queryItems
        self.headers = headers
        self.body = body
    }

    public func header(_ lowercasedName: String) -> String? {
        headers[lowercasedName.lowercased()]
    }
}

public enum McpHttpParseResult: Equatable, Sendable {
    case incomplete
    case complete(McpHttpRequest, consumedBytes: Int)
    case invalid(String)
}

public enum McpHttpCodec {
    private static let headerDelim = Data([0x0D, 0x0A, 0x0D, 0x0A]) // \r\n\r\n

    public static func parseRequest(from buffer: Data) -> McpHttpParseResult {
        guard let range = buffer.range(of: headerDelim) else {
            if buffer.count > 65_536 {
                return .invalid("HTTP header too large")
            }
            return .incomplete
        }
        let headerData = buffer[..<range.lowerBound]
        guard let headerText = String(data: headerData, encoding: .utf8) else {
            return .invalid("Non-UTF8 HTTP header")
        }
        let lines = headerText.components(separatedBy: "\r\n")
        guard let requestLine = lines.first, !requestLine.isEmpty else {
            return .invalid("Empty HTTP request line")
        }
        let parts = requestLine.split(separator: " ", omittingEmptySubsequences: true)
        guard parts.count >= 2 else {
            return .invalid("Malformed HTTP request line")
        }
        let method = String(parts[0]).uppercased()
        let target = String(parts[1])

        var headers: [String: String] = [:]
        for line in lines.dropFirst() {
            guard let colon = line.firstIndex(of: ":") else { continue }
            let k = line[..<colon].trimmingCharacters(in: .whitespaces).lowercased()
            let v = line[line.index(after: colon)...].trimmingCharacters(in: .whitespaces)
            headers[k] = v
        }

        let contentLength: Int
        if let lenStr = headers["content-length"] {
            guard let parsed = Int(lenStr), parsed >= 0, parsed <= 4 * 1024 * 1024 else {
                return .invalid("Invalid Content-Length")
            }
            contentLength = parsed
        } else {
            contentLength = 0
        }

        let bodyStart = range.upperBound
        let needed = bodyStart + contentLength
        guard buffer.count >= needed else {
            return .incomplete
        }
        let body = Data(buffer[bodyStart..<needed])

        let (path, queryItems) = splitTarget(target)
        let req = McpHttpRequest(
            method: method,
            target: target,
            path: path,
            queryItems: queryItems,
            headers: headers,
            body: body
        )
        return .complete(req, consumedBytes: needed)
    }

    public static func splitTarget(_ target: String) -> (String, [String: String]) {
        guard let qIdx = target.firstIndex(of: "?") else {
            return (target, [:])
        }
        let path = String(target[..<qIdx])
        let qStr = String(target[target.index(after: qIdx)...])
        var items: [String: String] = [:]
        for pair in qStr.split(separator: "&") {
            let kv = pair.split(separator: "=", maxSplits: 1)
            if let rawK = kv.first {
                let k = String(rawK).removingPercentEncoding ?? String(rawK)
                let v = kv.count > 1 ? (String(kv[1]).removingPercentEncoding ?? String(kv[1])) : ""
                items[k] = v
            }
        }
        return (path, items)
    }

    public static func buildResponse(
        statusCode: Int,
        reason: String,
        body: Data,
        contentType: String = "application/json; charset=utf-8",
        extraHeaders: [String: String] = [:]
    ) -> Data {
        var lines = [
            "HTTP/1.1 \(statusCode) \(reason)",
            "Content-Type: \(contentType)",
            "Content-Length: \(body.count)",
            "Access-Control-Allow-Origin: *",
            "Access-Control-Allow-Methods: GET, POST, OPTIONS",
            "Access-Control-Allow-Headers: Content-Type, Authorization, Mcp-Session-Id",
            "Connection: close",
        ]
        for (k, v) in extraHeaders.sorted(by: { $0.key < $1.key }) {
            lines.append("\(k): \(v)")
        }
        var out = Data((lines.joined(separator: "\r\n") + "\r\n\r\n").utf8)
        out.append(body)
        return out
    }

    public static func isAuthorized(request: McpHttpRequest, expectedToken: String?) -> Bool {
        guard let token = expectedToken, !token.isEmpty else {
            return true
        }
        if let auth = request.header("authorization") {
            let prefix = "bearer "
            if auth.lowercased().hasPrefix(prefix) {
                let provided = String(auth.dropFirst(prefix.count)).trimmingCharacters(in: .whitespaces)
                if provided == token {
                    return true
                }
            }
        }
        if let qTok = request.queryItems["token"], qTok == token {
            return true
        }
        return false
    }
}

public struct McpArguments: Sendable, Equatable {
    public let rawJSON: Data

    public init(rawJSON: Data = Data("{}".utf8)) {
        self.rawJSON = rawJSON
    }

    private func decodeObject() -> [String: Any] {
        (try? JSONSerialization.jsonObject(with: rawJSON, options: [])) as? [String: Any] ?? [:]
    }

    public func string(_ key: String) -> String? {
        decodeObject()[key] as? String
    }

    public func bool(_ key: String) -> Bool? {
        decodeObject()[key] as? Bool
    }

    public func double(_ key: String) -> Double? {
        (decodeObject()[key] as? NSNumber)?.doubleValue
    }

    public func int(_ key: String) -> Int? {
        (decodeObject()[key] as? NSNumber)?.intValue
    }
}

public struct McpToolResult: Sendable {
    public let text: String
    public let isError: Bool

    public init(text: String, isError: Bool = false) {
        self.text = text
        self.isError = isError
    }
}

public enum McpProtocolSchema {
    public static let protocolVersion = "2025-03-26"
    public static let serverName = "chitu-regress-ios"
    public static let serverVersion = "1.0.1"

    public static func toolsListPayload() -> [[String: Any]] {
        [
            [
                "name": "get_device_status",
                "description": "Return current iPhone/iPad/macOS device metadata, connected GCController state, battery telemetry, polling Hz, supported CoreHaptics localities, live sticks/triggers/buttons, 360-degree sweep progress, and 6-axis GCMotion IMU readings.",
                "inputSchema": [
                    "type": "object",
                    "properties": [:] as [String: Any],
                ],
            ],
            [
                "name": "refresh_controllers",
                "description": "Trigger GCController discovery and refresh the attached gamepad snapshot.",
                "inputSchema": [
                    "type": "object",
                    "properties": [:] as [String: Any],
                ],
            ],
            [
                "name": "reset_interactive_tracking",
                "description": "Reset the interactive 18-button test matrix and L/R 360-degree stick sweep counters.",
                "inputSchema": [
                    "type": "object",
                    "properties": [:] as [String: Any],
                ],
            ],
            [
                "name": "play_haptic_pulse",
                "description": "Trigger a single CoreHaptics continuous impulse on a specific controller motor locality.",
                "inputSchema": [
                    "type": "object",
                    "properties": [
                        "locality": [
                            "type": "string",
                            "enum": ["default", "left_grip", "right_grip", "left_trigger", "right_trigger"],
                            "description": "Target motor locality.",
                        ],
                        "intensity": [
                            "type": "number",
                            "minimum": 0.05,
                            "maximum": 1.0,
                            "description": "Rumble intensity 0.05..1.0 (default 0.75).",
                        ],
                        "sharpness": [
                            "type": "number",
                            "minimum": 0.0,
                            "maximum": 1.0,
                            "description": "Haptic sharpness 0.0..1.0 (default 0.50).",
                        ],
                        "duration_ms": [
                            "type": "integer",
                            "minimum": 50,
                            "maximum": 2000,
                            "description": "Pulse duration in milliseconds (default 220).",
                        ],
                    ],
                    "required": ["locality"],
                ],
            ],
            [
                "name": "run_gamepad_suite",
                "description": "Execute automated GC1-GC7 acceptance suite on the connected Apple GCController (extendedGamepad, battery, stick rest center, grip & trigger CoreHaptics, 6-axis GCMotion IMU, and interactive coverage).",
                "inputSchema": [
                    "type": "object",
                    "properties": [:] as [String: Any],
                ],
            ],
            [
                "name": "run_ble_kr_suite",
                "description": "Execute Mobapad BLE kr GATT (0xFF00/FF01/FF02) KR1-KR8 acceptance suite via CoreBluetooth.",
                "inputSchema": [
                    "type": "object",
                    "properties": [
                        "read_only": [
                            "type": "boolean",
                            "description": "When true, skip KR5-KR7 write-readback-restore checks (default false).",
                        ],
                    ],
                ],
            ],
            [
                "name": "run_all_regression",
                "description": "Run full acceptance regression combining GC1-GC7 and optionally BLE kr KR1-KR8, returning the full report summary.",
                "inputSchema": [
                    "type": "object",
                    "properties": [
                        "include_ble_kr": [
                            "type": "boolean",
                            "description": "Include CoreBluetooth kr KR1-KR8 suite (default true).",
                        ],
                        "read_only_kr": [
                            "type": "boolean",
                            "description": "Run BLE kr in read-only mode (default false).",
                        ],
                    ],
                ],
            ],
            [
                "name": "get_latest_report",
                "description": "Return the latest regression report in JSON or Markdown format.",
                "inputSchema": [
                    "type": "object",
                    "properties": [
                        "format": [
                            "type": "string",
                            "enum": ["json", "markdown"],
                            "description": "Report output format (default markdown).",
                        ],
                    ],
                ],
            ],
            [
                "name": "get_logs",
                "description": "Return recent timestamped diagnostic log lines from the app and CoreBluetooth stack.",
                "inputSchema": [
                    "type": "object",
                    "properties": [
                        "limit": [
                            "type": "integer",
                            "minimum": 1,
                            "maximum": 200,
                            "description": "Maximum number of tail log lines to return (default 50).",
                        ],
                    ],
                ],
            ],
        ]
    }
}

public enum McpJsonRpcDispatcher {
    public typealias ToolExecutor = @Sendable (String, McpArguments) async -> McpToolResult

    /// Handles a single JSON-RPC 2.0 MCP message body. Returns `(httpStatus, reason, jsonData)`.
    /// Notifications with no `id` return status `202` with empty body per Streamable HTTP spec.
    public static func handle(
        body: Data,
        executeTool: ToolExecutor
    ) async -> (Int, String, Data) {
        guard let rawObj = try? JSONSerialization.jsonObject(with: body, options: []),
              let req = rawObj as? [String: Any]
        else {
            return (200, "OK", encodeError(id: NSNull(), code: -32700, message: "Parse error: invalid JSON"))
        }

        let reqId = req["id"]
        guard let method = req["method"] as? String else {
            return (200, "OK", encodeError(id: reqId ?? NSNull(), code: -32600, message: "Invalid Request: missing method"))
        }

        // JSON-RPC notifications (no id) -> 202 Accepted
        if reqId == nil || reqId is NSNull {
            return (202, "Accepted", Data())
        }
        let id = reqId!
        let params = (req["params"] as? [String: Any]) ?? [:]

        switch method {
        case "initialize":
            let result: [String: Any] = [
                "protocolVersion": McpProtocolSchema.protocolVersion,
                "capabilities": [
                    "tools": ["listChanged": false],
                ],
                "serverInfo": [
                    "name": McpProtocolSchema.serverName,
                    "version": McpProtocolSchema.serverVersion,
                ],
                "instructions": "Control chitu-regress-ios running on iPhone, iPad, or macOS after pairing the controller in system Bluetooth settings.",
            ]
            return (200, "OK", encodeResult(id: id, result: result))

        case "ping":
            return (200, "OK", encodeResult(id: id, result: [:] as [String: Any]))

        case "tools/list":
            let result: [String: Any] = [
                "tools": McpProtocolSchema.toolsListPayload(),
            ]
            return (200, "OK", encodeResult(id: id, result: result))

        case "tools/call":
            guard let name = params["name"] as? String, !name.isEmpty else {
                return (200, "OK", encodeError(id: id, code: -32602, message: "Invalid params: missing tool name"))
            }
            let argObj = (params["arguments"] as? [String: Any]) ?? [:]
            let argData = (try? JSONSerialization.data(withJSONObject: argObj, options: [])) ?? Data("{}".utf8)
            let toolRes = await executeTool(name, McpArguments(rawJSON: argData))
            let result: [String: Any] = [
                "content": [
                    [
                        "type": "text",
                        "text": toolRes.text,
                    ],
                ],
                "isError": toolRes.isError,
            ]
            return (200, "OK", encodeResult(id: id, result: result))

        default:
            return (200, "OK", encodeError(id: id, code: -32601, message: "Method not found: \(method)"))
        }
    }

    public static func encodeResult(id: Any, result: [String: Any]) -> Data {
        let obj: [String: Any] = [
            "jsonrpc": "2.0",
            "id": id,
            "result": result,
        ]
        return (try? JSONSerialization.data(withJSONObject: obj, options: [.sortedKeys])) ?? Data("{}".utf8)
    }

    public static func encodeError(id: Any, code: Int, message: String) -> Data {
        let obj: [String: Any] = [
            "jsonrpc": "2.0",
            "id": id,
            "error": [
                "code": code,
                "message": message,
            ],
        ]
        return (try? JSONSerialization.data(withJSONObject: obj, options: [.sortedKeys])) ?? Data("{}".utf8)
    }
}
