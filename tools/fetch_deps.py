#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Fetch external build & flashing dependencies into ./third_party/ (clean-room).

Downloads ONLY public upstream packages on demand so this repository stays
100% pure GPL-3.0-or-later source code with zero bundled proprietary binaries:
  1. pi32v2-llvm toolchain (https://github.com/jvitkauskas/pi32v2-llvm/releases)
     - Verified against upstream SHA256SUMS!
  2. Official JieLi BR23 SDK (https://github.com/Jieli-Tech/fw-AC63_BT_SDK)
     - Sparse-checked out (`include_lib` + `cpu/br23/liba`) to save bandwidth.
  3. jl-uboot-tool (https://github.com/kagaimiq/jl-uboot-tool) for USB flashing.
"""
import argparse
import hashlib
import os
import platform
import shutil
import subprocess
import sys
import tarfile
import urllib.request
import zipfile

TOOLCHAIN_REPO = "https://github.com/jvitkauskas/pi32v2-llvm/releases/download"
DEFAULT_TOOLCHAIN_TAG = "pi32v2-23.1.6-1"
DEFAULT_TOOLCHAIN_VER = "23.1.6-1"

SDK_REPO = "https://github.com/Jieli-Tech/fw-AC63_BT_SDK.git"
DEFAULT_SDK_TAG = "ac63_bt_sdk_release_v2.1.0"
SDK_PINNED_SHA256 = {
    "cpu/br23/liba/btctrler.a": "88bf4daf026df900152b12241acbb779d095ab6b91106898375aa84d9d9a28c0",
    "cpu/br23/liba/btstack.a": "0d8f15aafb53c7c55e368bbd62d3234a71646ed84ce1cdf4729263f051f30933",
}

UBOOT_TOOL_REPO = "https://github.com/kagaimiq/jl-uboot-tool.git"


def detect_host_triple() -> tuple[str, str]:
    sys_name = platform.system().lower()
    mach = platform.machine().lower()
    if mach in ("arm64", "aarch64"):
        arch = "arm64"
    elif mach in ("x86_64", "amd64"):
        arch = "x64"
    else:
        raise RuntimeError(f"Unsupported host architecture: {mach}")

    if sys_name == "darwin":
        return f"macos-{arch}", ".tar.xz"
    if sys_name == "linux":
        return f"linux-{arch}", ".tar.xz"
    if sys_name == "windows":
        return f"windows-{arch}", ".zip"
    raise RuntimeError(f"Unsupported host OS: {sys_name}")


def download_file(url: str, dst: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(dst)), exist_ok=True)
    print(f"Downloading {url} ...")
    req = urllib.request.Request(url, headers={"User-Agent": "chitu-pro2-cfw-fetch/1.0"})
    with urllib.request.urlopen(req, timeout=120) as resp, open(dst, "wb") as out:
        total = int(resp.headers.get("Content-Length") or 0)
        done = 0
        while True:
            chunk = resp.read(256 * 1024)
            if not chunk:
                break
            out.write(chunk)
            done += len(chunk)
            if total > 0:
                pct = (done * 100) // total
                print(f"\r  {done / (1024*1024):.1f} / {total / (1024*1024):.1f} MiB ({pct}%)", end="", flush=True)
    if total > 0:
        print()


def sha256_file(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(256 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def fetch_toolchain(third_party: str, tag: str, ver: str) -> str:
    triple, ext = detect_host_triple()
    base_name = f"pi32v2-llvm-{ver}-{triple}"
    asset = base_name + ext
    install_dir = os.path.join(third_party, "pi32v2-llvm", base_name)
    clang_bin = os.path.join(install_dir, "bin", "pi32v2-clang" + (".exe" if ext == ".zip" else ""))
    if os.path.exists(clang_bin):
        print(f"[OK] Toolchain already installed: {install_dir}")
        return os.path.join(install_dir, "bin")

    archive_path = os.path.join(third_party, "downloads", asset)
    sums_path = os.path.join(third_party, "downloads", f"SHA256SUMS-{tag}")
    download_file(f"{TOOLCHAIN_REPO}/{tag}/SHA256SUMS", sums_path)

    expected_sha = None
    with open(sums_path, "r", encoding="utf-8") as f:
        for ln in f:
            parts = ln.strip().split()
            if len(parts) >= 2 and os.path.basename(parts[-1]) == asset:
                expected_sha = parts[0].lower()
                break

    if not os.path.exists(archive_path) or (expected_sha and sha256_file(archive_path) != expected_sha):
        download_file(f"{TOOLCHAIN_REPO}/{tag}/{asset}", archive_path)

    actual_sha = sha256_file(archive_path)
    if expected_sha and actual_sha != expected_sha:
        raise RuntimeError(f"SHA-256 mismatch for {asset}: got {actual_sha}, expected {expected_sha}")
    print(f"[OK] SHA-256 verified: {actual_sha[:16]}...")

    extract_root = os.path.join(third_party, "pi32v2-llvm")
    os.makedirs(extract_root, exist_ok=True)
    print(f"Extracting {asset} -> {extract_root} ...")
    if ext == ".zip":
        with zipfile.ZipFile(archive_path) as zf:
            zf.extractall(extract_root)
    else:
        with tarfile.open(archive_path, "r:xz") as tf:
            tf.extractall(extract_root)

    if not os.path.exists(clang_bin):
        raise RuntimeError(f"Expected compiler not found after extraction: {clang_bin}")
    print(f"[OK] Toolchain ready: {os.path.join(install_dir, 'bin')}")
    return os.path.join(install_dir, "bin")


def verify_sdk_hashes(sdk_dir: str, tag: str) -> None:
    if tag != DEFAULT_SDK_TAG:
        return
    for rel, expected in SDK_PINNED_SHA256.items():
        full = os.path.join(sdk_dir, rel)
        if not os.path.exists(full):
            raise RuntimeError(f"SDK archive missing: {full}")
        actual = sha256_file(full)
        if actual != expected:
            raise RuntimeError(
                f"SDK ABI hash mismatch for {rel}: got {actual}, expected {expected} ({DEFAULT_SDK_TAG})"
            )
    print(f"[OK] Verified fw-AC63_BT_SDK ({tag}) BT library SHA-256 digests.")


def fetch_sdk(third_party: str, tag: str) -> str:
    sdk_dir = os.path.join(third_party, "fw-AC63_BT_SDK")
    marker = os.path.join(sdk_dir, "cpu", "br23", "liba", "btstack.a")
    if os.path.exists(marker):
        print(f"[OK] JieLi BR23 SDK already present: {sdk_dir}")
        verify_sdk_hashes(sdk_dir, tag)
        return sdk_dir

    if os.path.exists(sdk_dir):
        shutil.rmtree(sdk_dir)
    print(f"Sparse-cloning official JieLi BR23 SDK ({tag}) -> {sdk_dir} ...")
    subprocess.run(
        [
            "git", "clone", "--depth", "1", "--branch", tag,
            "--filter=blob:none", "--sparse", SDK_REPO, sdk_dir,
        ],
        check=True,
    )
    subprocess.run(
        ["git", "-C", sdk_dir, "sparse-checkout", "set", "include_lib", "cpu/br23/liba", "cpu/br23/tools"],
        check=True,
    )
    if not os.path.exists(marker):
        raise RuntimeError(f"SDK sparse checkout incomplete: missing {marker}")
    verify_sdk_hashes(sdk_dir, tag)
    print(f"[OK] JieLi BR23 SDK ready: {sdk_dir}")
    return sdk_dir


def patch_uboot_tool_win32(tool_dir: str) -> bool:
    """Harden upstream jl-uboot-tool/scsiio/win32port.py for 64-bit Windows safety.

    Upstream win32port.py defines LPSECURITY_ATTRIBUTES as 32-bit DWORD, comments out
    DeviceIoControl.argtypes (truncating 64-bit HANDLE/pointers on Win64 ctypes),
    and omits SCSIDev.__del__ (leaking open \\\\.\\HardDiskVolume handles after `reset`).
    Idempotent: safe to run repeatedly.
    """
    win32port = os.path.join(tool_dir, "scsiio", "win32port.py")
    if not os.path.exists(win32port):
        return False
    with open(win32port, "r", encoding="utf-8") as f:
        orig = f.read()

    src = orig
    src = src.replace(
        "LPSECURITY_ATTRIBUTES = DWORD # ???",
        "LPSECURITY_ATTRIBUTES = ctypes.c_void_p",
    )
    src = src.replace(
        "LPSECURITY_ATTRIBUTES = DWORD",
        "LPSECURITY_ATTRIBUTES = ctypes.c_void_p",
    )
    src = src.replace(
        "#DeviceIoControl.argtypes = [HANDLE, DWORD, ctypes.c_void_p, DWORD, ctypes.c_void_p, DWORD, ctypes.POINTER(DWORD), ctypes.c_void_p]",
        "DeviceIoControl.argtypes = [HANDLE, DWORD, ctypes.c_void_p, DWORD, ctypes.c_void_p, DWORD, ctypes.POINTER(DWORD), ctypes.c_void_p]",
    )
    src = src.replace(
        "FILE_SHARE_READ|FILE_SHARE_WRITE, 0,\n                             OPEN_EXISTING, 0, 0)",
        "FILE_SHARE_READ|FILE_SHARE_WRITE, None,\n                             OPEN_EXISTING, 0, None)",
    )
    src = src.replace(
        "ctypes.byref(xlen), 0)",
        "ctypes.byref(xlen), None)",
    )
    if "def __del__(self):" not in src and "    def close(self):" in src:
        src = src.replace(
            "    def close(self):",
            "    def __del__(self):\n        self.close()\n\n    def close(self):",
            1,
        )

    if src != orig:
        with open(win32port, "w", encoding="utf-8") as f:
            f.write(src)
        print(f"[OK] Patched {win32port} for 64-bit Windows safety (HANDLE/argtypes/__del__)")
        return True
    return False


def fetch_uboot_tool(third_party: str) -> str:
    tool_dir = os.path.join(third_party, "jl-uboot-tool")
    marker = os.path.join(tool_dir, "jluboottool.py")
    if os.path.exists(marker):
        print(f"[OK] jl-uboot-tool already present: {tool_dir}")
        patch_uboot_tool_win32(tool_dir)
        return tool_dir
    print(f"Cloning jl-uboot-tool -> {tool_dir} ...")
    subprocess.run(["git", "clone", "--depth", "1", UBOOT_TOOL_REPO, tool_dir], check=True)
    patch_uboot_tool_win32(tool_dir)
    print(f"[OK] jl-uboot-tool ready: {tool_dir}")
    return tool_dir


def main() -> int:
    ap = argparse.ArgumentParser(description="Fetch pi32v2-llvm toolchain, JieLi BR23 SDK, and jl-uboot-tool")
    ap.add_argument("--toolchain-tag", default=DEFAULT_TOOLCHAIN_TAG)
    ap.add_argument("--toolchain-ver", default=DEFAULT_TOOLCHAIN_VER)
    ap.add_argument("--sdk-tag", default=DEFAULT_SDK_TAG)
    ap.add_argument("--skip-toolchain", action="store_true")
    ap.add_argument("--skip-sdk", action="store_true")
    ap.add_argument("--skip-flasher", action="store_true")
    ap.add_argument("--write-local-mk", action="store_true",
                    help="Generate local.mk pointing to ./third_party/ (overwrites local.mk)")
    args = ap.parse_args()

    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    third_party = os.path.join(repo_root, "third_party")
    os.makedirs(third_party, exist_ok=True)

    tc_bin = None
    sdk_dir = None
    if not args.skip_toolchain:
        tc_bin = fetch_toolchain(third_party, args.toolchain_tag, args.toolchain_ver)
    if not args.skip_sdk:
        sdk_dir = fetch_sdk(third_party, args.sdk_tag)
    if not args.skip_flasher:
        fetch_uboot_tool(third_party)

    if args.write_local_mk:
        lines = ["# Auto-generated by tools/fetch_deps.py"]
        if tc_bin:
            lines.append(f"TOOLCHAIN_BIN := {os.path.relpath(tc_bin, repo_root)}")
        if sdk_dir:
            lines.append(f"SDK_DIR       := {os.path.relpath(sdk_dir, repo_root)}")
        lines.append("# Point CFG_SOURCE to your own 1 MiB Flash backup, decrypted stock 0.22 image, or 880B cfg_tool.bin:")
        lines.append("# CFG_SOURCE  := backup_1m.bin")
        mk_path = os.path.join(repo_root, "local.mk")
        with open(mk_path, "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
        print(f"[OK] Wrote {mk_path}")

    print("\nAll dependencies ready! Next:")
    print("  1) Run host tests : make test")
    print("  2) Build firmware : make editions CFG_SOURCE=<your_backup_1m.bin_or_stock_dec.bin>")
    return 0


if __name__ == "__main__":
    sys.exit(main())
