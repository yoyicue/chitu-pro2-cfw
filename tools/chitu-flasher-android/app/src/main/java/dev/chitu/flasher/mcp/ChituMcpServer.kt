// SPDX-License-Identifier: GPL-3.0-or-later
package dev.chitu.flasher.mcp

import dev.chitu.flasher.core.L10n
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import org.json.JSONArray
import org.json.JSONObject
import java.io.BufferedInputStream
import java.io.ByteArrayOutputStream
import java.io.OutputStream
import java.net.Inet4Address
import java.net.InetAddress
import java.net.NetworkInterface
import java.net.ServerSocket
import java.net.Socket
import java.security.MessageDigest
import java.security.SecureRandom

/**
 * Zero-dependency embedded HTTP/1.1 JSON-RPC 2.0 MCP server for Chitu Flasher Android.
 * Mirrors tools/chitu-regress-ios so host agents can inspect logs, probe USB BOT, and drive
 * flashing workflows over Wi-Fi LAN even while the phone's USB-C port is attached to the controller.
 */
class ChituMcpServer(
    private val scope: CoroutineScope,
    private val port: Int = DEFAULT_PORT,
    private val handler: McpToolHandler,
    private val onLog: (String) -> Unit,
) {
    interface McpToolHandler {
        fun getHealth(): JSONObject
        fun listTools(): JSONArray
        suspend fun callTool(name: String, arguments: JSONObject): JSONObject
    }

    companion object {
        const val DEFAULT_PORT = 8766
        private const val MAX_BODY_BYTES = 4 * 1024 * 1024
        private const val TOKEN_ALPHABET = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789"

        fun generateToken(length: Int = 6): String {
            val rng = SecureRandom()
            return buildString(length) {
                repeat(length) {
                    append(TOKEN_ALPHABET[rng.nextInt(TOKEN_ALPHABET.length)])
                }
            }
        }

        fun detectLanIpv4(): String {
            var fallback: String? = null
            try {
                val ifaces = NetworkInterface.getNetworkInterfaces()?.toList().orEmpty()
                for (ni in ifaces) {
                    if (!ni.isUp || ni.isLoopback) continue
                    for (addr in ni.inetAddresses.toList()) {
                        if (addr !is Inet4Address || addr.isLoopbackAddress) continue
                        val ip = addr.hostAddress ?: continue
                        if (ni.name.startsWith("wlan", ignoreCase = true) ||
                            ip.startsWith("192.168.") ||
                            ip.startsWith("10.")
                        ) {
                            return ip
                        }
                        if (fallback == null) fallback = ip
                    }
                }
            } catch (_: Exception) {
            }
            return fallback ?: "127.0.0.1"
        }
    }

    val token: String = generateToken(6)

    @Volatile
    var boundPort: Int = port
        private set

    @Volatile
    var running: Boolean = false
        private set

    private var serverSocket: ServerSocket? = null
    private var acceptJob: Job? = null

    fun endpointUrl(): String = "http://${detectLanIpv4()}:$boundPort/mcp"

    fun start() {
        if (running) return
        val ss = try {
            ServerSocket(port, 16, InetAddress.getByName("0.0.0.0"))
        } catch (_: Exception) {
            ServerSocket(0, 16, InetAddress.getByName("0.0.0.0"))
        }
        serverSocket = ss
        boundPort = ss.localPort
        running = true
        onLog(L10n.t("MCP server started: ${endpointUrl()} (Token: $token)", "MCP 服务已启动: ${endpointUrl()} (Token: $token)"))

        acceptJob = scope.launch(Dispatchers.IO) {
            while (isActive && running) {
                val client = try {
                    ss.accept()
                } catch (_: Exception) {
                    break
                }
                launch(Dispatchers.IO) {
                    handleClient(client)
                }
            }
        }
    }

    fun stop() {
        running = false
        try {
            serverSocket?.close()
        } catch (_: Exception) {
        }
        serverSocket = null
        acceptJob?.cancel()
        acceptJob = null
    }

    private suspend fun handleClient(socket: Socket) {
        socket.use { sock ->
            sock.soTimeout = 30_000
            val input = BufferedInputStream(sock.getInputStream())
            val output = sock.getOutputStream()

            val requestLine = readAsciiLine(input) ?: return
            val parts = requestLine.split(" ")
            if (parts.size < 2) {
                writeResponse(output, 400, "Bad Request", """{"error":"malformed request line"}""")
                return
            }
            val method = parts[0].uppercase()
            val rawPath = parts[1].substringBefore('?')

            val headers = HashMap<String, String>()
            while (true) {
                val line = readAsciiLine(input) ?: break
                if (line.isEmpty()) break
                val idx = line.indexOf(':')
                if (idx > 0) {
                    headers[line.substring(0, idx).trim().lowercase()] = line.substring(idx + 1).trim()
                }
            }

            if (method == "GET" && rawPath == "/health") {
                val body = handler.getHealth().apply {
                    put("lan_ip", detectLanIpv4())
                    put("port", boundPort)
                }
                writeResponse(output, 200, "OK", body.toString())
                return
            }

            if (method == "POST" && rawPath == "/mcp") {
                val auth = headers["authorization"] ?: ""
                val expected = "Bearer $token"
                if (!constantTimeEquals(auth, expected)) {
                    writeResponse(output, 401, "Unauthorized", """{"error":"invalid bearer token"}""")
                    return
                }
                val contentLength = headers["content-length"]?.toIntOrNull() ?: 0
                if (contentLength < 0 || contentLength > MAX_BODY_BYTES) {
                    writeResponse(output, 413, "Payload Too Large", """{"error":"payload too large"}""")
                    return
                }
                val bodyBytes = readExact(input, contentLength)
                val bodyStr = String(bodyBytes, Charsets.UTF_8)
                val (httpCode, httpText, respJson) = dispatchJsonRpc(bodyStr)
                writeResponse(output, httpCode, httpText, respJson)
                return
            }

            writeResponse(output, 404, "Not Found", """{"error":"unknown endpoint $method $rawPath"}""")
        }
    }

    private suspend fun dispatchJsonRpc(rawBody: String): Triple<Int, String, String> {
        val req = try {
            JSONObject(rawBody)
        } catch (e: Exception) {
            return Triple(400, "Bad Request", jsonRpcError(JSONObject.NULL, -32700, "Parse error: ${e.message}"))
        }
        val id: Any = if (req.has("id")) req.get("id") else JSONObject.NULL
        val method = req.optString("method", "")

        if (method == "notifications/initialized" || method == "notifications/cancelled") {
            return Triple(202, "Accepted", "")
        }

        return try {
            val result: JSONObject = when (method) {
                "initialize" -> JSONObject().apply {
                    put("protocolVersion", "2024-11-05")
                    put("capabilities", JSONObject().put("tools", JSONObject()))
                    put(
                        "serverInfo",
                        JSONObject()
                            .put("name", "chitu-flasher-android")
                            .put("version", "1.0.2"),
                    )
                }
                "ping" -> JSONObject()
                "tools/list" -> JSONObject().put("tools", handler.listTools())
                "tools/call" -> {
                    val params = req.optJSONObject("params") ?: JSONObject()
                    val toolName = params.optString("name", "")
                    val toolArgs = params.optJSONObject("arguments") ?: JSONObject()
                    handler.callTool(toolName, toolArgs)
                }
                else -> return Triple(
                    200,
                    "OK",
                    jsonRpcError(id, -32601, "Method not found: $method"),
                )
            }
            val resp = JSONObject().apply {
                put("jsonrpc", "2.0")
                put("id", id)
                put("result", result)
            }
            Triple(200, "OK", resp.toString())
        } catch (e: Exception) {
            Triple(200, "OK", jsonRpcError(id, -32000, e.message ?: e.javaClass.simpleName))
        }
    }

    private fun jsonRpcError(id: Any, code: Int, message: String): String =
        JSONObject().apply {
            put("jsonrpc", "2.0")
            put("id", id)
            put("error", JSONObject().put("code", code).put("message", message))
        }.toString()

    private fun writeResponse(output: OutputStream, status: Int, reason: String, body: String) {
        val bodyBytes = body.toByteArray(Charsets.UTF_8)
        val header = buildString {
            append("HTTP/1.1 $status $reason\r\n")
            append("Content-Type: application/json; charset=utf-8\r\n")
            append("Content-Length: ${bodyBytes.size}\r\n")
            append("Connection: close\r\n\r\n")
        }
        output.write(header.toByteArray(Charsets.US_ASCII))
        if (bodyBytes.isNotEmpty()) {
            output.write(bodyBytes)
        }
        output.flush()
    }

    private fun readAsciiLine(input: BufferedInputStream): String? {
        val baos = ByteArrayOutputStream(128)
        while (true) {
            val b = input.read()
            if (b == -1) return if (baos.size() == 0) null else baos.toString("US-ASCII")
            if (b == '\n'.code) break
            if (b != '\r'.code) baos.write(b)
            if (baos.size() > 8192) break
        }
        return baos.toString("US-ASCII")
    }

    private fun readExact(input: BufferedInputStream, len: Int): ByteArray {
        val buf = ByteArray(len)
        var off = 0
        while (off < len) {
            val n = input.read(buf, off, len - off)
            if (n <= 0) break
            off += n
        }
        return if (off == len) buf else buf.copyOf(off)
    }

    private fun constantTimeEquals(a: String, b: String): Boolean =
        MessageDigest.isEqual(a.toByteArray(Charsets.UTF_8), b.toByteArray(Charsets.UTF_8))
}
