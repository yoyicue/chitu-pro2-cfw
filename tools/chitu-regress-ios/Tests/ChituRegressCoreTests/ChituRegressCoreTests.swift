// SPDX-License-Identifier: GPL-3.0-or-later
// Unit tests for ChituRegressCore: kr wire framing, report JSON/Markdown schema, and stick sweep math.

import ChituRegressCore
import Foundation
import Testing

@Suite("ChituRegressCore")
struct ChituRegressCoreTests {
    @Test func reassemble142B7708ProfileAcross11Chunks() throws {
        var src = [UInt8](repeating: 0, count: 142)
        src[115] = 0x02
        src[116] = 80
        src[117] = 75
        src[118] = 0x17
        src[119] = 1
        src[126] = 2

        var reasm = KrPagedSubReassembler(cmd: 0x77, sub: 0x08)
        let total: UInt8 = 11
        var out: [UInt8]?
        for page in 1...total {
            let off = Int(page - 1) * 14
            let dlen = min(14, src.count - off)
            var pkt = [UInt8](repeating: 0, count: dlen + 6)
            pkt[0] = UInt8(dlen + 6)
            pkt[1] = 0x77
            pkt[2] = 0x08
            pkt[3] = total
            pkt[4] = page
            for i in 0..<dlen { pkt[5 + i] = src[off + i] }
            pkt[5 + dlen] = 0x01
            out = try reasm.feed(pkt)
        }
        let full = try #require(out)
        #expect(full == src)
        let summary = try KrCodec.parse7708Profile(full)
        #expect(summary.vibLeftPct == 80)
        #expect(summary.vibRightPct == 75)
        #expect(summary.motionSw6Axis == 1)
        #expect(summary.motionMapModel == 2)
    }

    @Test func reassemble6C11EightPagesAndParse20Slots() throws {
        var payload: [UInt8] = [97]
        for i in 0..<19 {
            let k = UInt8(0xA0 + i)
            payload.append(contentsOf: [k, 1, 0, 1, k])
        }
        payload.append(contentsOf: [KrConstants.keyM3, 0])
        #expect(payload.count == 98)

        var reasm = KrPagedSlot13Reassembler(cmd: 0x6C, sub: 0x11)
        let total: UInt8 = 8
        var out: [UInt8]?
        for page in 1...total {
            let off = Int(page - 1) * 13
            let dlen = min(13, payload.count - off)
            var pkt = [UInt8](repeating: 0, count: dlen + 7)
            pkt[0] = UInt8(dlen + 7)
            pkt[1] = 0x6C
            pkt[2] = 0x11
            pkt[3] = 0x03
            pkt[4] = total
            pkt[5] = page
            for i in 0..<dlen { pkt[6 + i] = payload[off + i] }
            pkt[6 + dlen] = 0x00
            out = try reasm.feed(pkt)
        }
        let full = try #require(out)
        let entries = try KrCodec.parse6C11Entries(full)
        #expect(entries.count == 20)
        #expect(entries[19].srcKr == KrConstants.keyM3)
        #expect(entries[19].groups.isEmpty)
    }

    @Test func buildAndParse6C10And6C12Roundtrip() throws {
        let entry = KrRemapSlotEntry(
            srcKr: KrConstants.keyM3,
            groups: [KrRemapGroup(groupType: 0x00, codes: [0xA4, 0xA7])]
        )
        let pkt = KrCodec.build6C10Set(slot: 0x00, entry: entry, sn: 0x55)
        #expect(pkt == [0x0B, 0x6C, 0x10, 0x00, 0x03, 0x01, 0x00, 0x02, 0xA4, 0xA7, 0x55])

        var reply = pkt
        reply[2] = 0x12
        let parsed = try KrCodec.parse6C12Single(reply, expectedSrc: KrConstants.keyM3)
        #expect(parsed == entry)
    }

    @Test func parseVersionStatusAndDockWake() throws {
        let verPkt: [UInt8] = [
            0x12, 0x84, 0x01, 0x03, 0x56, 0x21, 0x15, 0x00, 0x00,
            0x00, 0x00, 0x01, 0x00, 0x00, 0x01, 0x13, 0xA0, 0x05,
        ]
        let ver = try KrCodec.parse8401Version(verPkt)
        #expect(ver.projectHex == "562115")
        #expect(ver.hwIdHex == "0113A0")
        #expect(ver.fwMajor == 1)
        #expect(ver.fwMinor == 0)

        let stPkt: [UInt8] = [
            0x11, 0x76, 85, 0x00, 0x00,
            0x00, 0x11, 0x22, 0x33, 0x44, 0x55,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x07,
        ]
        let st = try KrCodec.parse76Status(stPkt)
        #expect(st.batteryPct == 85)
        #expect(st.macString == "00:11:22:33:44:55")

        #expect(try KrCodec.parse840BDockWake([0x06, 0x84, 0x0B, 0x03, 0x01, 0x09]) == true)
        #expect(try KrCodec.parse840BDockWake([0x06, 0x84, 0x0B, 0x03, 0x00, 0x0A]) == false)
    }

    @Test func stickSweepTrackerFull360() {
        var sweep = StickSweepTracker()
        for deg in stride(from: 0.0, to: 360.0, by: 15.0) {
            let rad = deg * Double.pi / 180.0
            sweep.sample(x: Float(cos(rad)), y: Float(sin(rad)))
        }
        #expect(sweep.completedSectors == 8)
        #expect(sweep.isFullCircle)
    }

    @Test func reportJSONAndMarkdownSchema() throws {
        var rpt = RegressionReport(
            tool: "chitu-regress-ios",
            toolVersion: "1.0.0",
            generatedAt: "2026-11-28T16:20:00.000Z",
            os: "ios",
            arch: "arm64",
            deviceModel: "iPhone16,2",
            osVersion: "iOS 18.0"
        )
        var s = SuiteReport(suite: "apple_gc", transport: "GCController (Xbox Wireless Controller)")
        s.recordPass(id: "GC1", title: "Discovery", detail: "extendedGamepad OK", durationMs: 2)
        s.recordSkip(id: "GC6", title: "IMU", detail: "no GCMotion")
        rpt.addSuite(s)

        #expect(rpt.allPassed)
        #expect(rpt.totalPassed == 1)
        #expect(rpt.totalSkipped == 1)

        let json = try rpt.toJSONString()
        #expect(json.contains("\"total_passed\" : 1"))
        #expect(json.contains("\"duration_ms\" : 2"))
        #expect(json.contains("\"status\" : \"PASS\""))

        let md = rpt.toMarkdown()
        #expect(md.contains("`PASS`"))
        #expect(md.contains("| `GC1` | Discovery | PASS | 2 | extendedGamepad OK |"))
    }
}
