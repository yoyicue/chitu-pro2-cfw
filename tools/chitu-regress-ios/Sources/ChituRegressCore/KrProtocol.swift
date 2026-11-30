// SPDX-License-Identifier: GPL-3.0-or-later
// Mobapad Pro2-HD BLE `kr` wire framing, multi-page reassemblers, and parsers.

import Foundation

public enum KrConstants {
    public static let bleDefaultName = "Mobapad-Pro2-HD"
    public static let serviceUUIDString = "FF00"
    public static let txFF01UUIDString = "FF01"
    public static let rxFF02UUIDString = "FF02"
    public static let keyM3: UInt8 = 0x03
}

public enum KrProtocolError: Error, LocalizedError, Equatable {
    case malformedPacket(String)
    case unexpectedReply(String)
    case incompleteStream(String)

    public var errorDescription: String? {
        switch self {
        case .malformedPacket(let msg): return msg
        case .unexpectedReply(let msg): return msg
        case .incompleteStream(let msg): return msg
        }
    }
}

public struct KrVersionInfo: Equatable, Sendable {
    public let project: [UInt8]
    public let fwMajor: UInt8
    public let fwMinor: UInt8
    public let hwId: [UInt8]

    public var projectHex: String {
        project.map { String(format: "%02X", $0) }.joined()
    }

    public var hwIdHex: String {
        hwId.map { String(format: "%02X", $0) }.joined()
    }
}

public struct KrStatusInfo: Equatable, Sendable {
    public let batteryPct: UInt8
    public let macBE: [UInt8]

    public var macString: String {
        macBE.map { String(format: "%02X", $0) }.joined(separator: ":")
    }
}

public struct KrProfile7708Summary: Equatable, Sendable {
    public let totalLen: Int
    public let vibLeftPct: UInt8
    public let vibRightPct: UInt8
    public let motionSw6Axis: UInt8
    public let motionMapModel: UInt8
}

public struct KrRemapGroup: Equatable, Sendable {
    public let groupType: UInt8
    public let codes: [UInt8]

    public init(groupType: UInt8, codes: [UInt8]) {
        self.groupType = groupType
        self.codes = codes
    }
}

public struct KrRemapSlotEntry: Equatable, Sendable {
    public let srcKr: UInt8
    public let groups: [KrRemapGroup]

    public init(srcKr: UInt8, groups: [KrRemapGroup]) {
        self.srcKr = srcKr
        self.groups = groups
    }
}

public struct KrTestModeKeyEvent: Equatable, Sendable {
    public let lx: UInt8
    public let ly: UInt8
    public let rx: UInt8
    public let ry: UInt8
    public let l2: UInt8
    public let r2: UInt8
    public let rawMask40: UInt64
    public let keys: [UInt8]

    public var isRestNeutral: Bool {
        lx == 0x80 && ly == 0x80 && rx == 0x80 && ry == 0x80 && rawMask40 == 0 && keys.isEmpty
    }

    public var keyNames: [String] {
        keys.map { KrCodec.keyName($0) }
    }
}

public struct KrMacroStep: Equatable, Sendable {
    public let index: UInt8
    public let holdMs: UInt16
    public let gapMs: UInt16
    public let keys: [UInt8]
}

public struct KrMacroSlotSummary: Equatable, Sendable {
    public let macroKey: UInt8
    public let triggerMethod: UInt8
    public let cycleMs: UInt32
    public let steps: [KrMacroStep]
}

/// Reassembles `[len, cmd, sub, total_pages, page_idx(1..=total), data..., trail]` (`0x77/08`).
public struct KrPagedSubReassembler: Sendable {
    private let expectedCmd: UInt8
    private let expectedSub: UInt8
    public private(set) var totalPages: UInt8?
    private var pages: [UInt8: [UInt8]] = [:]

    public init(cmd: UInt8, sub: UInt8) {
        self.expectedCmd = cmd
        self.expectedSub = sub
    }

    public mutating func feed(_ pkt: [UInt8]) throws -> [UInt8]? {
        guard pkt.count >= 6, pkt[1] == expectedCmd, pkt[2] == expectedSub else {
            return nil
        }
        let plen = Int(pkt[0])
        guard plen >= 6, plen <= pkt.count else {
            throw KrProtocolError.malformedPacket("malformed paged packet len=\(plen) actual=\(pkt.count)")
        }
        let total = pkt[3]
        let idx = pkt[4]
        guard total >= 1, idx >= 1, idx <= total else {
            throw KrProtocolError.malformedPacket("invalid paged index \(idx)/\(total)")
        }
        if let prev = totalPages, prev != total {
            throw KrProtocolError.malformedPacket("total_pages changed mid-stream (\(prev) -> \(total))")
        }
        totalPages = total
        pages[idx] = Array(pkt[5..<(plen - 1)])
        if pages.count == Int(total) {
            var out: [UInt8] = []
            for p in 1...total {
                guard let chunk = pages[p] else {
                    throw KrProtocolError.incompleteStream("missing page \(p)/\(total)")
                }
                out.append(contentsOf: chunk)
            }
            return out
        }
        return nil
    }
}

/// Reassembles `[len, cmd, sub, slot, total_pages, page_idx(1..=total), data..., 0x00]` (`0x6C/11`).
public struct KrPagedSlot13Reassembler: Sendable {
    private let expectedCmd: UInt8
    private let expectedSub: UInt8
    public private(set) var totalPages: UInt8?
    private var pages: [UInt8: [UInt8]] = [:]

    public init(cmd: UInt8, sub: UInt8) {
        self.expectedCmd = cmd
        self.expectedSub = sub
    }

    public mutating func feed(_ pkt: [UInt8]) throws -> [UInt8]? {
        guard pkt.count >= 7, pkt[1] == expectedCmd, pkt[2] == expectedSub else {
            return nil
        }
        let plen = Int(pkt[0])
        guard plen >= 7, plen <= pkt.count else {
            throw KrProtocolError.malformedPacket("malformed slot13 packet len=\(plen) actual=\(pkt.count)")
        }
        let total = pkt[4]
        let idx = pkt[5]
        guard total >= 1, idx >= 1, idx <= total else {
            throw KrProtocolError.malformedPacket("invalid slot13 index \(idx)/\(total)")
        }
        if let prev = totalPages, prev != total {
            throw KrProtocolError.malformedPacket("slot13 total_pages mismatch (\(prev) vs \(total))")
        }
        totalPages = total
        pages[idx] = Array(pkt[6..<(plen - 1)])
        if pages.count == Int(total) {
            var out: [UInt8] = []
            for p in 1...total {
                guard let chunk = pages[p] else {
                    throw KrProtocolError.incompleteStream("missing slot13 page \(p)/\(total)")
                }
                out.append(contentsOf: chunk)
            }
            return out
        }
        return nil
    }
}

public enum KrCodec {
    public static func hexString(_ bytes: [UInt8]) -> String {
        bytes.map { String(format: "%02X", $0) }.joined(separator: " ")
    }

    public static func parse8401Version(_ pkt: [UInt8]) throws -> KrVersionInfo {
        guard pkt.count >= 18, pkt[0] == 0x12, pkt[1] == 0x84, pkt[2] == 0x01 else {
            throw KrProtocolError.unexpectedReply("unexpected 0x84/01 reply: \(hexString(pkt))")
        }
        return KrVersionInfo(
            project: [pkt[4], pkt[5], pkt[6]],
            fwMajor: pkt[11],
            fwMinor: pkt[13],
            hwId: [pkt[14], pkt[15], pkt[16]]
        )
    }

    public static func parse76Status(_ pkt: [UInt8]) throws -> KrStatusInfo {
        guard pkt.count >= 17, pkt[0] == 0x11, pkt[1] == 0x76 else {
            throw KrProtocolError.unexpectedReply("unexpected 0x76 reply: \(hexString(pkt))")
        }
        return KrStatusInfo(
            batteryPct: pkt[2],
            macBE: Array(pkt[5..<11])
        )
    }

    public static func parse840BDockWake(_ pkt: [UInt8]) throws -> Bool {
        guard pkt.count >= 6, pkt[1] == 0x84, pkt[2] == 0x0B else {
            throw KrProtocolError.unexpectedReply("unexpected 0x84/0B reply: \(hexString(pkt))")
        }
        return pkt[4] == 0x01
    }

    public static func parse7708Profile(_ payload: [UInt8]) throws -> KrProfile7708Summary {
        guard payload.count == 142 else {
            throw KrProtocolError.malformedPacket("expected 142B 0x77/08 profile dump, got \(payload.count)B")
        }
        guard payload[115] == 0x02 else {
            throw KrProtocolError.malformedPacket(
                String(format: "0x77/08 vibration marker [115] expected 0x02, got 0x%02X", payload[115])
            )
        }
        guard payload[118] == 0x17 else {
            throw KrProtocolError.malformedPacket(
                String(format: "0x77/08 motion marker [118] expected 0x17, got 0x%02X", payload[118])
            )
        }
        return KrProfile7708Summary(
            totalLen: payload.count,
            vibLeftPct: payload[116],
            vibRightPct: payload[117],
            motionSw6Axis: payload[119],
            motionMapModel: payload[126]
        )
    }

    public static func parse6C11Entries(_ payload: [UInt8]) throws -> [KrRemapSlotEntry] {
        guard !payload.isEmpty else {
            throw KrProtocolError.malformedPacket("empty 0x6C/11 remap payload")
        }
        let declared = Int(payload[0])
        guard 1 + declared <= payload.count else {
            throw KrProtocolError.malformedPacket("0x6C/11 declared len \(declared) exceeds \(payload.count)")
        }
        let end = 1 + declared
        var pos = 1
        var entries: [KrRemapSlotEntry] = []
        while pos < end {
            guard pos + 2 <= end else {
                throw KrProtocolError.malformedPacket("truncated 0x6C/11 entry header at \(pos)")
            }
            let srcKr = payload[pos]
            let grpCnt = Int(payload[pos + 1])
            pos += 2
            var groups: [KrRemapGroup] = []
            groups.reserveCapacity(grpCnt)
            for _ in 0..<grpCnt {
                guard pos + 2 <= end else {
                    throw KrProtocolError.malformedPacket("truncated 0x6C/11 group header at \(pos)")
                }
                let gtype = payload[pos]
                let kcnt = Int(payload[pos + 1])
                pos += 2
                guard pos + kcnt <= end else {
                    throw KrProtocolError.malformedPacket("truncated 0x6C/11 key list at \(pos)")
                }
                groups.append(KrRemapGroup(groupType: gtype, codes: Array(payload[pos..<(pos + kcnt)])))
                pos += kcnt
            }
            entries.append(KrRemapSlotEntry(srcKr: srcKr, groups: groups))
        }
        return entries
    }

    public static func parse6C12Single(_ pkt: [UInt8], expectedSrc: UInt8) throws -> KrRemapSlotEntry {
        guard pkt.count >= 7, pkt[1] == 0x6C, pkt[2] == 0x12, pkt[4] == expectedSrc else {
            throw KrProtocolError.unexpectedReply("unexpected 0x6C/12 reply: \(hexString(pkt))")
        }
        let plen = Int(pkt[0])
        guard plen <= pkt.count, plen >= 7 else {
            throw KrProtocolError.malformedPacket("invalid 0x6C/12 length \(plen)")
        }
        let grpCnt = Int(pkt[5])
        let end = plen - 1
        var pos = 6
        var groups: [KrRemapGroup] = []
        groups.reserveCapacity(grpCnt)
        for _ in 0..<grpCnt {
            guard pos + 2 <= end else {
                throw KrProtocolError.malformedPacket("truncated 0x6C/12 group")
            }
            let gtype = pkt[pos]
            let kcnt = Int(pkt[pos + 1])
            pos += 2
            guard pos + kcnt <= end else {
                throw KrProtocolError.malformedPacket("truncated 0x6C/12 key codes")
            }
            groups.append(KrRemapGroup(groupType: gtype, codes: Array(pkt[pos..<(pos + kcnt)])))
            pos += kcnt
        }
        return KrRemapSlotEntry(srcKr: expectedSrc, groups: groups)
    }

    public static func build6C10Set(slot: UInt8, entry: KrRemapSlotEntry, sn: UInt8) -> [UInt8] {
        var pkt: [UInt8] = [0x00, 0x6C, 0x10, slot, entry.srcKr, UInt8(entry.groups.count)]
        for g in entry.groups {
            pkt.append(g.groupType)
            pkt.append(UInt8(g.codes.count))
            pkt.append(contentsOf: g.codes)
        }
        pkt.append(sn)
        pkt[0] = UInt8(pkt.count)
        return pkt
    }

    public static let max3AStepKeys: Int = 10
    public static let capFullMacroExport: UInt16 = 0x0001
    public static let capAtomic2EReenable: UInt16 = 0x0002
    public static let capsRequiredForMacroWrite: UInt16 = capFullMacroExport | capAtomic2EReenable

    public static func build2EMacroTrigger(macroKey: UInt8, method: UInt8, sn: UInt8) -> [UInt8] {
        [0x07, 0x2E, 0x00, 0x00, macroKey, method, sn]
    }

    public static func parse5313Caps(_ pkt: [UInt8]) -> UInt16 {
        guard pkt.count >= 8, pkt[1] == 0x53, pkt[2] == 0x13, pkt[4] == 0x00 else {
            return 0
        }
        return UInt16(pkt[5]) | (UInt16(pkt[6]) << 8)
    }

    /// Combines Key Test enter/body/exit outcomes so exit failure is NEVER silently swallowed.
    public static func combineKeyTestLifecycle<T>(
        enterError: Error?,
        bodyResult: Result<T, Error>,
        exitError: Error?
    ) throws -> T {
        if let enterErr = enterError {
            if let exitErr = exitError {
                throw KrProtocolError.unexpectedReply(
                    "Key Test enter failed (\(enterErr.localizedDescription)) and exit cleanup also failed (\(exitErr.localizedDescription))"
                )
            }
            throw enterErr
        }
        switch (bodyResult, exitError) {
        case (.success(let value), nil):
            return value
        case (.success, let exitErr?):
            throw KrProtocolError.unexpectedReply(
                "Key Test exit (0x01 0x04) failed; device may remain in test mode 0x02: \(exitErr.localizedDescription)"
            )
        case (.failure(let bodyErr), nil):
            throw bodyErr
        case (.failure(let bodyErr), let exitErr?):
            throw KrProtocolError.unexpectedReply(
                "Key Test failed (\(bodyErr.localizedDescription)) and exit cleanup (0x01 0x04) also failed (\(exitErr.localizedDescription))"
            )
        }
    }

    public static func build3ASetMacroStep(
        macroKey: UInt8,
        triggerMethod: UInt8,
        stepIndex: UInt8,
        holdMs: UInt16,
        gapMs: UInt16,
        keys: [UInt8],
        sn: UInt8
    ) throws -> [UInt8] {
        guard keys.count <= max3AStepKeys else {
            throw KrProtocolError.malformedPacket(
                "0x3A single-frame macro step supports at most \(max3AStepKeys) keys (got \(keys.count))"
            )
        }
        guard stepIndex < 80 else {
            throw KrProtocolError.malformedPacket("0x3A macro step index \(stepIndex) out of range (0..79)")
        }
        var pkt: [UInt8] = [
            UInt8(10 + keys.count),
            0x3A,
            macroKey,
            triggerMethod,
            stepIndex,
            UInt8(holdMs >> 8),
            UInt8(holdMs & 0xFF),
            UInt8(gapMs >> 8),
            UInt8(gapMs & 0xFF),
        ]
        pkt.append(contentsOf: keys)
        pkt.append(sn)
        return pkt
    }

    private static let remap6C11BudgetBytes = 254
    private static let remap6C11StickSwapBytes = 5
    private static let remap6C11TempM3Bytes = 6 // [M3, grp_cnt=1, type=0, cnt=2, L, R]
    private static let remap6C11ButtonSlotCount = 20

    private static func remapEntry6C11Bytes(_ entry: KrRemapSlotEntry) -> Int {
        guard let first = entry.groups.first, !first.codes.isEmpty else {
            return 2
        }
        return 2 + entry.groups.reduce(0) { $0 + 2 + $1.codes.count }
    }

    private static func isStickGroupKey(_ srcKr: UInt8) -> Bool {
        srcKr == 0xD0 || srcKr == 0xE0 || srcKr == 0xF0
    }

    /// Preflight gate before any destructive KR5 M3 write: unconditionally requires lossless export
    /// + atomic restore capability (`0x53/13`) even when `m3Macro == nil` (older firmware with a
    /// fixed 1024B export buffer can silently omit M3 when M1/M2 are populated), and rejects configs
    /// that cannot be restored without truncation (including the 254B `0x6C/11` table budget).
    public static func validateKR5M3Restorable(
        full6C11Entries: [KrRemapSlotEntry],
        single6C12M3: KrRemapSlotEntry,
        m3Macro: KrMacroSlotSummary?,
        macroTotalPages: UInt8,
        fwCaps: UInt16
    ) throws {
        guard (fwCaps & capsRequiredForMacroWrite) == capsRequiredForMacroWrite else {
            throw KrProtocolError.unexpectedReply(
                String(
                    format: "firmware does not advertise full 0x79/01 macro export & atomic 0x2E restore (0x53/13 caps=0x%04X); cannot verify whether M3 has a hidden macro",
                    fwCaps
                )
            )
        }
        let btnSlots = full6C11Entries.filter { !isStickGroupKey($0.srcKr) }.count
        guard btnSlots >= remap6C11ButtonSlotCount else {
            throw KrProtocolError.unexpectedReply(
                "0x6C/11 remap dump only contains \(btnSlots)/\(remap6C11ButtonSlotCount) button slots (legacy table truncated at 254B ceiling); refusing destructive KR5 write"
            )
        }
        guard let fullM3 = full6C11Entries.first(where: { $0.srcKr == KrConstants.keyM3 }) else {
            throw KrProtocolError.unexpectedReply("M3 slot absent from 0x6C/11 full remap dump (possible truncation)")
        }
        guard fullM3 == single6C12M3 else {
            throw KrProtocolError.unexpectedReply(
                "M3 0x6C/12 reply (\(single6C12M3.groups.count) groups) truncated vs 0x6C/11 (\(fullM3.groups.count) groups)"
            )
        }
        for grp in fullM3.groups where grp.groupType != 0x00 && !grp.codes.isEmpty {
            throw KrProtocolError.unexpectedReply(
                String(
                    format: "M3 remap contains non-gamepad group type 0x%02X rejected by 0x6C/10 restore; refusing destructive KR5 write",
                    grp.groupType
                )
            )
        }
        let stickSwaps = full6C11Entries.filter { isStickGroupKey($0.srcKr) }.count
        let total6C11Bytes = full6C11Entries.reduce(0) { $0 + remapEntry6C11Bytes($1) }
        guard total6C11Bytes <= remap6C11BudgetBytes else {
            throw KrProtocolError.unexpectedReply(
                "0x6C/11 remap table uses \(total6C11Bytes)B > \(remap6C11BudgetBytes)B firmware budget; refusing destructive KR5 write"
            )
        }
        guard stickSwaps >= 3 || total6C11Bytes + remap6C11StickSwapBytes <= remap6C11BudgetBytes else {
            throw KrProtocolError.unexpectedReply(
                "0x6C/11 remap table uses \(total6C11Bytes)/\(remap6C11BudgetBytes)B with only \(stickSwaps)/3 stick group swaps visible (a hidden 5B group swap may be truncated above the 254B restore budget); refusing destructive KR5 write"
            )
        }
        let m3Bytes = remapEntry6C11Bytes(fullM3)
        let tempTotal = max(0, total6C11Bytes - m3Bytes) + remap6C11TempM3Bytes
        guard tempTotal <= remap6C11BudgetBytes else {
            throw KrProtocolError.unexpectedReply(
                "temporary KR5 M3=L+R write would require \(tempTotal)B > \(remap6C11BudgetBytes)B budget; refusing destructive KR5 write"
            )
        }
        let restoreLen = build6C10Set(slot: 0x00, entry: fullM3, sn: 0x00).count
        guard restoreLen <= 20 else {
            throw KrProtocolError.unexpectedReply(
                "M3 remap requires \(restoreLen)B > 20B single 0x6C/10 frame"
            )
        }
        guard macroTotalPages <= 253 else {
            throw KrProtocolError.unexpectedReply(
                "0x79/01 macro dump reached \(macroTotalPages)/255 pages (near wire limit; possible tail truncation)"
            )
        }
        if let m = m3Macro {
            guard m.steps.count <= 80 else {
                throw KrProtocolError.unexpectedReply("M3 macro exceeds 80 steps (\(m.steps.count))")
            }
            for s in m.steps {
                guard s.index < 80 else {
                    throw KrProtocolError.unexpectedReply("M3 macro step index \(s.index) out of range")
                }
                guard s.keys.count <= max3AStepKeys else {
                    throw KrProtocolError.unexpectedReply(
                        "M3 macro step \(s.index) has \(s.keys.count) keys > \(max3AStepKeys)-key 0x3A limit"
                    )
                }
            }
        }
    }

    /// Validates post-`0x2E` M3 macro readback without EVER falling back to destructive `0x3A` step-0 wipes.
    public static func verifyKR5MacroAfterAtomic2E(
        expected: KrMacroSlotSummary,
        actual: KrMacroSlotSummary?
    ) throws {
        guard let cur = actual else {
            throw KrProtocolError.unexpectedReply(
                "atomic 0x2E re-enable did not reactivate original M3 macro (\(expected.steps.count) steps); refusing destructive 0x3A overwrite"
            )
        }
        guard cur == expected else {
            throw KrProtocolError.unexpectedReply(
                "M3 macro was modified concurrently during KR5 (expected \(expected.steps.count) steps / \(expected.cycleMs)ms cycle, got \(cur.steps.count) steps / \(cur.cycleMs)ms cycle); refusing destructive 0x3A overwrite"
            )
        }
    }

    public static func build8001SetMacroCycle(
        slot: UInt8,
        macroKey: UInt8,
        cycleMs: UInt32,
        sn: UInt8
    ) -> [UInt8] {
        [
            0x0A,
            0x80,
            0x01,
            slot,
            macroKey,
            UInt8((cycleMs >> 24) & 0xFF),
            UInt8((cycleMs >> 16) & 0xFF),
            UInt8((cycleMs >> 8) & 0xFF),
            UInt8(cycleMs & 0xFF),
            sn,
        ]
    }

    /// Canonical 40-bit `0x07` bit position -> Mobapad App 1-byte `kr` key code table.
    public static let keyTestBitTable: [(bit: UInt8, code: UInt8, name: String)] = [
        (0, 0xA0, "A"),
        (1, 0xA1, "B"),
        (2, 0xA2, "X"),
        (3, 0xA3, "Y"),
        (6, 0xD1, "LEFT"),
        (7, 0xD2, "RIGHT"),
        (8, 0xD3, "UP"),
        (9, 0xD4, "DOWN"),
        (11, 0xAB, "PLUS"),
        (12, 0xA4, "L"),
        (13, 0xA5, "ZL"),
        (14, 0xA6, "L3"),
        (15, 0xA7, "R"),
        (16, 0xA8, "ZR"),
        (17, 0xA9, "R3"),
        (20, 0xAA, "MINUS"),
        (21, 0xAC, "CAPTURE"),
        (22, 0xAE, "CFG/T"),
        (23, 0xAD, "HOME"),
        (24, 0x01, "GL(M1)"),
        (25, 0x02, "GR(M2)"),
        (26, 0x03, "M(M3)"),
    ]

    public static func keyName(_ code: UInt8) -> String {
        keyTestBitTable.first(where: { $0.code == code })?.name ?? "UNKNOWN"
    }

    public static func parse07TestKeyEvent(_ pkt: [UInt8]) throws -> KrTestModeKeyEvent {
        guard pkt.count >= 17, pkt[0] == 0x11, pkt[1] == 0x07 else {
            throw KrProtocolError.unexpectedReply("unexpected 0x07 key-test packet: \(hexString(pkt))")
        }
        let mask40: UInt64 =
            UInt64(pkt[6])
            | (UInt64(pkt[7]) << 8)
            | (UInt64(pkt[8]) << 16)
            | (UInt64(pkt[9]) << 24)
            | (UInt64(pkt[12]) << 32)
        var keys: [UInt8] = []
        var knownMask: UInt64 = 0
        for entry in keyTestBitTable {
            let bitMask = UInt64(1) << UInt64(entry.bit)
            knownMask |= bitMask
            if (mask40 & bitMask) != 0 {
                keys.append(entry.code)
            }
        }
        guard (mask40 & ~knownMask) == 0 else {
            throw KrProtocolError.malformedPacket(
                String(format: "0x07 packet contains unmapped bits: 0x%010llX", mask40 & ~knownMask)
            )
        }
        return KrTestModeKeyEvent(
            lx: pkt[2],
            ly: pkt[3],
            rx: pkt[4],
            ry: pkt[5],
            l2: pkt[10],
            r2: pkt[11],
            rawMask40: mask40,
            keys: keys
        )
    }

    /// Validates a `0x07` Key Test idle frame: all 4 stick axes centered (`0x80 +/- 12`) AND zero stuck keys.
    public static func validate07IdleEvent(_ ev: KrTestModeKeyEvent) throws {
        let tol = 12
        guard abs(Int(ev.lx) - 0x80) <= tol,
              abs(Int(ev.ly) - 0x80) <= tol,
              abs(Int(ev.rx) - 0x80) <= tol,
              abs(Int(ev.ry) - 0x80) <= tol else {
            throw KrProtocolError.unexpectedReply(
                "0x07 idle stick center out of range: (\(ev.lx),\(ev.ly),\(ev.rx),\(ev.ry))"
            )
        }
        guard ev.keys.isEmpty else {
            throw KrProtocolError.unexpectedReply(
                "0x07 idle check detected stuck key(s): \(ev.keyNames)"
            )
        }
    }

    public static func parse7901Macros(_ payload: [UInt8]) throws -> [KrMacroSlotSummary] {
        if payload.count <= 7 {
            return []
        }
        var pos = 0
        var out: [KrMacroSlotSummary] = []
        while pos < payload.count {
            guard pos + 7 <= payload.count else {
                throw KrProtocolError.malformedPacket("truncated 0x79/01 macro slot header at \(pos)")
            }
            let macroKey = payload[pos]
            let triggerMethod = payload[pos + 1]
            let cycleMs =
                (UInt32(payload[pos + 2]) << 24)
                | (UInt32(payload[pos + 3]) << 16)
                | (UInt32(payload[pos + 4]) << 8)
                | UInt32(payload[pos + 5])
            let stepCount = Int(payload[pos + 6])
            pos += 7
            var steps: [KrMacroStep] = []
            steps.reserveCapacity(stepCount)
            for _ in 0..<stepCount {
                guard pos + 6 <= payload.count else {
                    throw KrProtocolError.malformedPacket("truncated 0x79/01 macro step header at \(pos)")
                }
                let idx = payload[pos]
                let holdMs = (UInt16(payload[pos + 1]) << 8) | UInt16(payload[pos + 2])
                let gapMs = (UInt16(payload[pos + 3]) << 8) | UInt16(payload[pos + 4])
                let kcnt = Int(payload[pos + 5])
                pos += 6
                guard pos + kcnt <= payload.count else {
                    throw KrProtocolError.malformedPacket("truncated 0x79/01 macro step keys at \(pos)")
                }
                let keys = Array(payload[pos..<(pos + kcnt)])
                pos += kcnt
                steps.append(KrMacroStep(index: idx, holdMs: holdMs, gapMs: gapMs, keys: keys))
            }
            out.append(
                KrMacroSlotSummary(
                    macroKey: macroKey,
                    triggerMethod: triggerMethod,
                    cycleMs: cycleMs,
                    steps: steps
                )
            )
        }
        return out
    }
}
