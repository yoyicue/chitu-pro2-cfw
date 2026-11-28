#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Zero-dependency host stdio MCP bridge & CLI client for chitu-regress-ios.

Usage:
  1. Register as a standard stdio MCP server (Antigravity / Claude / Cursor):
       python3 tools/chitu-regress-ios/chitu_ios_mcp.py \\
         --url http://<iphone-lan-ip>:8765/mcp --token <6-char-token>

  2. Or invoke tools directly from any terminal (no MCP client restart needed):
       python3 tools/chitu-regress-ios/chitu_ios_mcp.py --url http://<ip>:8765/mcp --token <tok> health
       python3 tools/chitu-regress-ios/chitu_ios_mcp.py --url http://<ip>:8765/mcp --token <tok> list
       python3 tools/chitu-regress-ios/chitu_ios_mcp.py --url http://<ip>:8765/mcp --token <tok> call get_device_status
       python3 tools/chitu-regress-ios/chitu_ios_mcp.py --url http://<ip>:8765/mcp --token <tok> call run_all_regression '{"include_ble_kr":true}'

  3. On macOS, pass --discover to auto-locate `_chitu-mcp._tcp` over Bonjour via `dns-sd`.
"""

import argparse
import json
import os
import re
import subprocess
import sys
import urllib.error
import urllib.request


def discover_bonjour_url(timeout: float = 3.0) -> str | None:
    """Best-effort macOS Bonjour lookup for `_chitu-mcp._tcp` via `dns-sd`."""
    try:
        proc = subprocess.Popen(
            ["dns-sd", "-B", "_chitu-mcp._tcp", "local."],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
        )
    except FileNotFoundError:
        return None
    instance = None
    try:
        import time

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = proc.stdout.readline() if proc.stdout else ""
            if not line:
                break
            m = re.search(r"Add\s+\d+\s+\d+\s+local\.\s+_chitu-mcp\._tcp\.\s+(.+)$", line.strip())
            if m:
                instance = m.group(1).strip()
                break
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=1)
        except subprocess.TimeoutExpired:
            proc.kill()

    if not instance:
        return None

    proc2 = subprocess.Popen(
        ["dns-sd", "-L", instance, "_chitu-mcp._tcp", "local."],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
    )
    try:
        import time

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = proc2.stdout.readline() if proc2.stdout else ""
            if not line:
                break
            m = re.search(r"can be reached at\s+([^\s:]+):(\d+)", line)
            if m:
                host = m.group(1).rstrip(".")
                port = m.group(2)
                return f"http://{host}:{port}/mcp"
    finally:
        proc2.terminate()
        try:
            proc2.wait(timeout=1)
        except subprocess.TimeoutExpired:
            proc2.kill()
    return None


_DIRECT_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def http_post_jsonrpc(url: str, payload: bytes, token: str | None, timeout: float = 60.0) -> tuple[int, bytes]:
    headers = {"Content-Type": "application/json"}
    if token:
        headers["Authorization"] = f"Bearer {token}"
    req = urllib.request.Request(url, data=payload, headers=headers, method="POST")
    try:
        with _DIRECT_OPENER.open(req, timeout=timeout) as resp:
            return resp.status, resp.read()
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read()


def http_get_health(url: str, timeout: float = 5.0) -> dict:
    health_url = re.sub(r"/mcp/?$", "/health", url)
    with _DIRECT_OPENER.open(health_url, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def run_stdio_bridge(url: str, token: str | None) -> int:
    """Forward newline-delimited JSON-RPC 2.0 MCP traffic between stdin/stdout and the iOS HTTP endpoint."""
    for raw_line in sys.stdin:
        line = raw_line.strip()
        if not line:
            continue
        status, body = http_post_jsonrpc(url, line.encode("utf-8"), token)
        if status == 202 or not body:
            continue
        if status >= 400:
            try:
                req_obj = json.loads(line)
                req_id = req_obj.get("id")
            except Exception:
                req_id = None
            err = {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {
                    "code": -32000,
                    "message": f"HTTP {status} from {url}: {body.decode('utf-8', errors='replace')}",
                },
            }
            sys.stdout.write(json.dumps(err) + "\n")
            sys.stdout.flush()
            continue
        sys.stdout.write(body.decode("utf-8").strip() + "\n")
        sys.stdout.flush()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="MCP stdio bridge & CLI for chitu-regress-ios")
    parser.add_argument(
        "--url",
        default=os.environ.get("CHITU_IOS_MCP_URL"),
        help="Remote MCP endpoint, e.g. http://<iphone-ip>:8765/mcp (or set CHITU_IOS_MCP_URL)",
    )
    parser.add_argument(
        "--token",
        default=os.environ.get("CHITU_IOS_MCP_TOKEN"),
        help="Bearer token displayed in the iOS app (or set CHITU_IOS_MCP_TOKEN)",
    )
    parser.add_argument(
        "--discover",
        action="store_true",
        help="Auto-discover _chitu-mcp._tcp on macOS via Bonjour dns-sd",
    )

    sub = parser.add_subparsers(dest="cmd")
    sub.add_parser("stdio", help="Run as a standard stdio MCP bridge (default when no subcommand is given)")
    sub.add_parser("health", help="Query GET /health on the iOS app")
    sub.add_parser("list", help="Call tools/list and print tool schemas")
    p_call = sub.add_parser("call", help="Invoke a single MCP tool and print its text output")
    p_call.add_argument("tool_name", help="Tool name, e.g. get_device_status or run_all_regression")
    p_call.add_argument("arguments", nargs="?", default="{}", help="JSON object string of arguments")

    args = parser.parse_args()
    url = args.url
    if not url and args.discover:
        url = discover_bonjour_url()
    if not url:
        parser.error("Provide --url http://<iphone-ip>:8765/mcp (or --discover on macOS)")

    cmd = args.cmd or "stdio"
    if cmd == "stdio":
        return run_stdio_bridge(url, args.token)

    if cmd == "health":
        print(json.dumps(http_get_health(url), indent=2, ensure_ascii=False))
        return 0

    if cmd == "list":
        req = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/list"}).encode("utf-8")
        status, body = http_post_jsonrpc(url, req, args.token)
        if status != 200:
            sys.stderr.write(f"HTTP {status}: {body.decode('utf-8', errors='replace')}\n")
            return 1
        print(json.dumps(json.loads(body.decode("utf-8")), indent=2, ensure_ascii=False))
        return 0

    if cmd == "call":
        tool_args = json.loads(args.arguments)
        req = json.dumps(
            {
                "jsonrpc": "2.0",
                "id": 1,
                "method": "tools/call",
                "params": {"name": args.tool_name, "arguments": tool_args},
            }
        ).encode("utf-8")
        status, body = http_post_jsonrpc(url, req, args.token, timeout=120.0)
        if status != 200:
            sys.stderr.write(f"HTTP {status}: {body.decode('utf-8', errors='replace')}\n")
            return 1
        resp = json.loads(body.decode("utf-8"))
        if "error" in resp:
            sys.stderr.write(json.dumps(resp["error"], ensure_ascii=False) + "\n")
            return 1
        result = resp.get("result", {})
        for block in result.get("content", []):
            if block.get("type") == "text":
                print(block.get("text", ""))
        return 1 if result.get("isError") else 0

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
