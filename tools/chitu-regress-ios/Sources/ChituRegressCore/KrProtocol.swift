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

/// Reassembles `[len, cmd, sub, total_pages, page_idx(1..=total), data..., trail]` (`0x77/08`).
public struct KrPagedSubReassembler: Sendable {
    private let expectedCmd: UInt8
    private let expectedSub: UInt8
    private var totalPages: UInt8?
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
    private var totalPages: UInt8?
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
}
