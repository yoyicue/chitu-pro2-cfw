#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Cross-compile `chitu-regress` from macOS (with `cargo-zigbuild` + `zig`) for:
#   - macOS ARM64 (`aarch64-apple-darwin`) & Intel (`x86_64-apple-darwin`)
#   - Windows x64 (`x86_64-pc-windows-gnullvm`) & ARM64 (`aarch64-pc-windows-gnullvm`)
#   - Linux x64 (`x86_64-unknown-linux-gnu.2.28`) & ARM64 (`aarch64-unknown-linux-gnu.2.28`)
#   - Android Root ARM64 (`aarch64-unknown-linux-musl`, 100% static, zero libudev/glibc/D-Bus)
#
# Output binaries are staged in `tools/chitu-regress/target/dist/`.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

DIST_DIR="$SCRIPT_DIR/target/dist"
mkdir -p "$DIST_DIR"

TARGETS="${1:-all}"

build_linux_udev_stub() {
    local zig_target="$1"
    local stub_dir="$2"
    mkdir -p "$stub_dir/lib/pkgconfig"

    cat > "$stub_dir/udev_stub.c" <<'EOF'
/* Minimal ELF ABI link stub for runtime libudev.so.1 (used by gilrs-core on Linux). */
#define S(fn) void fn(void) {}
S(udev_new) S(udev_ref) S(udev_unref) S(udev_set_userdata) S(udev_get_userdata)
S(udev_list_entry_get_next) S(udev_list_entry_get_by_name) S(udev_list_entry_get_name) S(udev_list_entry_get_value)
S(udev_device_ref) S(udev_device_unref) S(udev_device_get_udev)
S(udev_device_new_from_syspath) S(udev_device_new_from_devnum)
S(udev_device_new_from_subsystem_sysname) S(udev_device_new_from_device_id) S(udev_device_new_from_environment)
S(udev_device_get_parent) S(udev_device_get_parent_with_subsystem_devtype)
S(udev_device_get_devpath) S(udev_device_get_subsystem) S(udev_device_get_devtype)
S(udev_device_get_syspath) S(udev_device_get_sysname) S(udev_device_get_sysnum)
S(udev_device_get_devnode) S(udev_device_get_is_initialized)
S(udev_device_get_devlinks_list_entry) S(udev_device_get_properties_list_entry) S(udev_device_get_tags_list_entry)
S(udev_device_get_property_value) S(udev_device_get_driver) S(udev_device_get_devnum)
S(udev_device_get_action) S(udev_device_get_sysattr_value) S(udev_device_set_sysattr_value)
S(udev_device_get_sysattr_list_entry) S(udev_device_get_seqnum) S(udev_device_get_usec_since_initialized)
S(udev_device_has_tag)
S(udev_monitor_ref) S(udev_monitor_unref) S(udev_monitor_get_udev)
S(udev_monitor_new_from_netlink) S(udev_monitor_enable_receiving)
S(udev_monitor_set_receive_buffer_size) S(udev_monitor_get_fd) S(udev_monitor_receive_device)
S(udev_monitor_filter_add_match_subsystem_devtype) S(udev_monitor_filter_add_match_tag)
S(udev_monitor_filter_update) S(udev_monitor_filter_remove)
S(udev_enumerate_ref) S(udev_enumerate_unref) S(udev_enumerate_get_udev)
S(udev_enumerate_new) S(udev_enumerate_add_match_subsystem) S(udev_enumerate_add_nomatch_subsystem)
S(udev_enumerate_add_match_sysattr) S(udev_enumerate_add_nomatch_sysattr)
S(udev_enumerate_add_match_property) S(udev_enumerate_add_match_tag)
S(udev_enumerate_add_match_parent) S(udev_enumerate_add_match_is_initialized)
S(udev_enumerate_add_match_sysname) S(udev_enumerate_add_syspath)
S(udev_enumerate_scan_devices) S(udev_enumerate_scan_subsystems) S(udev_enumerate_get_list_entry)
S(udev_queue_ref) S(udev_queue_unref) S(udev_queue_get_udev) S(udev_queue_new)
S(udev_queue_get_udev_is_active) S(udev_queue_get_queue_is_empty) S(udev_queue_get_fd) S(udev_queue_flush)
S(udev_util_encode_string)
EOF

    zig cc -target "$zig_target" -shared -fPIC \
        -Wl,-soname,libudev.so.1 \
        "$stub_dir/udev_stub.c" \
        -o "$stub_dir/lib/libudev.so.1"
    ln -sf libudev.so.1 "$stub_dir/lib/libudev.so"

    cat > "$stub_dir/lib/pkgconfig/libudev.pc" <<EOF
prefix=$stub_dir
libdir=\${prefix}/lib
Name: libudev
Description: Runtime libudev.so.1 ABI stub for cross-linking
Version: 252
Libs: -L\${libdir} -ludev
EOF
}

build_macos() {
    echo ">>> Building macOS ARM64 (aarch64-apple-darwin)..."
    cargo build --release --target aarch64-apple-darwin
    cp target/aarch64-apple-darwin/release/chitu-regress "$DIST_DIR/chitu-regress-macos-arm64"

    echo ">>> Building macOS Intel (x86_64-apple-darwin)..."
    cargo build --release --target x86_64-apple-darwin
    cp target/x86_64-apple-darwin/release/chitu-regress "$DIST_DIR/chitu-regress-macos-x86_64"
}

build_windows() {
    echo ">>> Building Windows x64 (x86_64-pc-windows-gnullvm)..."
    cargo zigbuild --release --target x86_64-pc-windows-gnullvm
    cp target/x86_64-pc-windows-gnullvm/release/chitu-regress.exe "$DIST_DIR/chitu-regress-windows-x86_64.exe"

    echo ">>> Building Windows ARM64 (aarch64-pc-windows-gnullvm)..."
    cargo zigbuild --release --target aarch64-pc-windows-gnullvm
    cp target/aarch64-pc-windows-gnullvm/release/chitu-regress.exe "$DIST_DIR/chitu-regress-windows-arm64.exe"
}

build_linux_one() {
    local rust_target="$1"
    local zig_target="$2"
    local out_name="$3"
    local stub_dir="$SCRIPT_DIR/target/linux-stub-$rust_target"

    echo ">>> Building Linux $out_name ($rust_target.2.28)..."
    build_linux_udev_stub "$zig_target" "$stub_dir"

    PKG_CONFIG_ALLOW_CROSS=1 \
    PKG_CONFIG_PATH="$stub_dir/lib/pkgconfig" \
    cargo zigbuild --release --target "${rust_target}.2.28"

    cp "target/$rust_target/release/chitu-regress" "$DIST_DIR/$out_name"
}

build_linux() {
    build_linux_one x86_64-unknown-linux-gnu x86_64-linux-gnu.2.28 chitu-regress-linux-x86_64
    build_linux_one aarch64-unknown-linux-gnu aarch64-linux-gnu.2.28 chitu-regress-linux-arm64
}

build_android() {
    echo ">>> Building Android Root ARM64 static CLI (aarch64-unknown-linux-musl, --no-default-features --features android-root)..."
    RUSTFLAGS="-C target-feature=+crt-static" \
    cargo zigbuild --release \
        --target aarch64-unknown-linux-musl \
        --no-default-features --features android-root
    cp target/aarch64-unknown-linux-musl/release/chitu-regress "$DIST_DIR/chitu-regress-android-arm64"
}

case "$TARGETS" in
    all)
        build_macos
        build_windows
        build_linux
        build_android
        ;;
    macos)   build_macos ;;
    windows) build_windows ;;
    linux)   build_linux ;;
    android) build_android ;;
    *)
        echo "Usage: $0 [all|macos|windows|linux|android]" >&2
        exit 2
        ;;
esac

echo ""
echo "=== Cross-Compiled Release Binaries ($DIST_DIR) ==="
ls -lh "$DIST_DIR"
file "$DIST_DIR"/*
