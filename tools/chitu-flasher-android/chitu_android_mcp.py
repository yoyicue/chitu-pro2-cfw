#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Zero-dependency host stdio MCP bridge & CLI client for chitu-flasher-android.

Usage:
  1. Register as a standard stdio MCP server:
       python3 tools/chitu-flasher-android/chitu_android_mcp.py \
         --url http://<phone-lan-ip>:8766/mcp --token <6-char-token>

  2. Or invoke tools directly from any terminal:
       python3 tools/chitu-flasher-android/chitu_android_mcp.py --url http://<ip>:8766/mcp --token <tok> health
       python3 tools/chitu-flasher-android/chitu_android_mcp.py --url http://<ip>:8766/mcp --token <tok> list
       python3 tools/chitu-flasher-android/chitu_android_mcp.py --url http://<ip>:8766/mcp --token <tok> call get_status
       python3 tools/chitu-flasher-android/chitu_android_mcp.py --url http://<ip>:8766/mcp --token <tok> call usb_probe_br23
       python3 tools/chitu-flasher-android/chitu_android_mcp.py --url http://<ip>:8766/mcp --token <tok> upload-fw <path_to_bankA.bin>
"""

import argparse
import base64
import json
import os
import re
import sys
import urllib.error
import urllib.request

_DIRECT_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def http_post_jsonrpc(url: str, payload: bytes, token: str | None, timeout: float = 120.0) -> tuple[int, bytes]:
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
    for raw_line in sys.stdin:
        line = raw_line.strip()
        if not line:
            continue
        status, body = http_post_jsonrpc(url, line.encode("utf-8"), token)
        if status == 202 or not body:
            continue
        if status >= 400:
            try:
                req_id = json.loads(line).get("id")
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


def call_tool_and_print(url: str, token: str | None, tool_name: str, tool_args: dict) -> int:
    req = json.dumps(
        {
            "jsonrpc": "2.0",
            "id": 1,
            "method": "tools/call",
            "params": {"name": tool_name, "arguments": tool_args},
        }
    ).encode("utf-8")
    status, body = http_post_jsonrpc(url, req, token)
    if status != 200:
        sys.stderr.write(f"HTTP {status}: {body.decode('utf-8', errors='replace')}\n")
        return 1
    obj = json.loads(body.decode("utf-8"))
    if "error" in obj:
        sys.stderr.write(json.dumps(obj["error"], indent=2, ensure_ascii=False) + "\n")
        return 1
    result = obj.get("result", {})
    for item in result.get("content", []):
        if item.get("type") == "text":
            print(item.get("text", ""))
    return 1 if result.get("isError") else 0


def main() -> int:
    parser = argparse.ArgumentParser(description="MCP stdio bridge & CLI for chitu-flasher-android")
    parser.add_argument(
        "--url",
        default=os.environ.get("CHITU_ANDROID_MCP_URL"),
        help="Remote MCP endpoint, e.g. http://<phone-ip>:8766/mcp (or CHITU_ANDROID_MCP_URL)",
    )
    parser.add_argument(
        "--token",
        default=os.environ.get("CHITU_ANDROID_MCP_TOKEN"),
        help="Bearer token displayed in Chitu Flasher (or CHITU_ANDROID_MCP_TOKEN)",
    )

    sub = parser.add_subparsers(dest="cmd")
    sub.add_parser("stdio", help="Run as standard stdio MCP bridge")
    sub.add_parser("health", help="Query GET /health on the Android app")
    sub.add_parser("list", help="Call tools/list and print schemas")

    p_call = sub.add_parser("call", help="Invoke an MCP tool")
    p_call.add_argument("tool_name")
    p_call.add_argument("arguments", nargs="?", default="{}")

    p_up = sub.add_parser("upload-fw", help="Upload and verify a local firmware .bin file via MCP")
    p_up.add_argument("path")

    p_upbk = sub.add_parser("upload-backup", help="Upload and verify a local 1 MiB backup .bin via MCP")
    p_upbk.add_argument("path")

    args = parser.parse_args()
    if not args.url:
        parser.error("Provide --url http://<phone-ip>:8766/mcp (or set CHITU_ANDROID_MCP_URL)")

    cmd = args.cmd or "stdio"
    if cmd == "stdio":
        return run_stdio_bridge(args.url, args.token)

    if cmd == "health":
        print(json.dumps(http_get_health(args.url), indent=2, ensure_ascii=False))
        return 0

    if cmd == "list":
        req = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/list"}).encode("utf-8")
        status, body = http_post_jsonrpc(args.url, req, args.token)
        if status != 200:
            sys.stderr.write(f"HTTP {status}: {body.decode('utf-8', errors='replace')}\n")
            return 1
        print(json.dumps(json.loads(body.decode("utf-8")), indent=2, ensure_ascii=False))
        return 0

    if cmd == "call":
        return call_tool_and_print(args.url, args.token, args.tool_name, json.loads(args.arguments))

    if cmd == "upload-fw":
        raw = open(args.path, "rb").read()
        return call_tool_and_print(
            args.url,
            args.token,
            "upload_firmware",
            {
                "filename": os.path.basename(args.path),
                "data_base64": base64.b64encode(raw).decode("ascii"),
            },
        )

    if cmd == "upload-backup":
        raw = open(args.path, "rb").read()
        return call_tool_and_print(
            args.url,
            args.token,
            "upload_backup",
            {
                "filename": os.path.basename(args.path),
                "data_base64": base64.b64encode(raw).decode("ascii"),
            },
        )

    return 0


if __name__ == "__main__":
    sys.exit(main())
