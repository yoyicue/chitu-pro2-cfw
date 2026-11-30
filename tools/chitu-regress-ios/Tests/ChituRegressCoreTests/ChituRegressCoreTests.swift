// SPDX-License-Identifier: GPL-3.0-or-later
// Unit tests for ChituRegressCore: kr wire framing, report JSON/Markdown schema, and stick sweep math.

@testable import ChituRegressCore
import Foundation
import Testing

@Suite("ChituRegressCore")
struct ChituRegressCoreTests {
    #if os(iOS)
    @Test @MainActor func diagnosticAudioDefaultsOnAndRemembersOptOut() throws {
        let suite = "DiagnosticAudioTests.\(UUID().uuidString)"
        let defaults = try #require(UserDefaults(suiteName: suite))
        defer { defaults.removePersistentDomain(forName: suite) }

        let gamepad = GamepadManager()
        let first = DiagnosticAudioTrack(gamepad: gamepad, defaults: defaults)
        #expect(first.isEnabled)
        #expect(!first.isPlaying)
        first.isEnabled = false

        let reopened = DiagnosticAudioTrack(gamepad: gamepad, defaults: defaults)
        #expect(!reopened.isEnabled)
        reopened.setServiceRunning(true)
        #expect(!reopened.isPlaying)
        reopened.setServiceRunning(false)
        reopened.isEnabled = true
        #expect(DiagnosticAudioTrack(gamepad: gamepad, defaults: defaults).isEnabled)
    }
    #endif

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

        // KR5 preflight MUST reject legacy mixed gamepad + mouse/keyboard M3 remaps before writing!
        let padKeys: [UInt8] = [
            0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9,
            0xAA, 0xAB, 0xAC, 0xD1, 0xD2, 0xD3, 0xD4, 0x01, 0x02,
        ]
        let base19 = padKeys.map { KrRemapSlotEntry(srcKr: $0, groups: [KrRemapGroup(groupType: 0x00, codes: [$0])]) }
        let mixedLegacy = KrRemapSlotEntry(
            srcKr: KrConstants.keyM3,
            groups: [
                KrRemapGroup(groupType: 0x00, codes: [0xA1]),
                KrRemapGroup(groupType: 0x02, codes: [0x04]),
            ]
        )
        #expect(throws: Error.self) {
            try KrCodec.validateKR5M3Restorable(
                full6C11Entries: base19 + [mixedLegacy],
                single6C12M3: mixedLegacy,
                m3Macro: nil,
                macroTotalPages: 1,
                fwCaps: KrCodec.capsRequiredForMacroWrite
            )
        }
        try KrCodec.validateKR5M3Restorable(
            full6C11Entries: base19 + [entry],
            single6C12M3: entry,
            m3Macro: nil,
            macroTotalPages: 1,
            fwCaps: KrCodec.capsRequiredForMacroWrite
        )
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

    @Test func decodeAll22ButtonsIn07TestKeyEvent() throws {
        var neutral = [UInt8](repeating: 0, count: 17)
        neutral[0] = 0x11
        neutral[1] = 0x07
        neutral[2] = 0x80
        neutral[3] = 0x80
        neutral[4] = 0x80
        neutral[5] = 0x80
        let ev0 = try KrCodec.parse07TestKeyEvent(neutral)
        #expect(ev0.isRestNeutral)

        for entry in KrCodec.keyTestBitTable {
            var pkt = neutral
            let mask = UInt64(1) << UInt64(entry.bit)
            pkt[6] = UInt8(mask & 0xFF)
            pkt[7] = UInt8((mask >> 8) & 0xFF)
            pkt[8] = UInt8((mask >> 16) & 0xFF)
            pkt[9] = UInt8((mask >> 24) & 0xFF)
            pkt[12] = UInt8((mask >> 32) & 0xFF)
            let ev = try KrCodec.parse07TestKeyEvent(pkt)
            #expect(!ev.isRestNeutral)
            #expect(ev.keys == [entry.code])
            #expect(ev.keyNames == [entry.name])
            // KR9 idle check MUST fail when any button is stuck even if all 4 sticks are centered!
            #expect(throws: KrProtocolError.self) {
                try KrCodec.validate07IdleEvent(ev)
            }
        }
        // Neutral 0x07 frame with centered sticks and zero keys passes KR9 idle validation
        try KrCodec.validate07IdleEvent(try KrCodec.parse07TestKeyEvent(neutral))

        // Multi-controller BLE selection MUST honor explicit targetName strictly (never hijacked by FF00/brand!)
        #expect(!KrBleClient.matchesTarget(deviceName: "Mobapad-Pro2-HD-Other", hasFF00: true, targetName: "Mobapad-Pro2-HD-Target"))
        #expect(KrBleClient.matchesTarget(deviceName: "Mobapad-Pro2-HD-Target", hasFF00: false, targetName: "Mobapad-Pro2-HD-Target"))
        let bench = [
            (name: "Mobapad-Pro2-HD-Other", hasFF00: true),
            (name: "Mobapad-Pro2-HD-Target", hasFF00: true),
        ]
        #expect(try KrBleClient.selectCandidateIndex(candidates: bench, targetName: "Mobapad-Pro2-HD-Target") == 1)
        #expect(try KrBleClient.selectCandidateIndex(candidates: [bench[0]], targetName: "Mobapad-Pro2-HD-Target") == nil)
        #expect(throws: KrBleError.self) {
            _ = try KrBleClient.selectCandidateIndex(candidates: bench, targetName: "Mobapad-Pro2-HD")
        }
    }

    @Test func parse7901DefaultM3MacroAndEmpty() throws {
        #expect(try KrCodec.parse7901Macros([0x00]).isEmpty)

        var payload: [UInt8] = [KrConstants.keyM3, 0x01, 0x00, 0x00, 0x03, 0x20, 0x05]
        let steps: [(UInt8, UInt16, UInt16, UInt8)] = [
            (0, 200, 600, 0xAD),
            (1, 200, 100, 0xD4),
            (2, 200, 100, 0xD4),
            (3, 200, 100, 0xD2),
            (4, 200, 100, 0xA0),
        ]
        for (idx, hold, gap, key) in steps {
            payload.append(idx)
            payload.append(UInt8(hold >> 8))
            payload.append(UInt8(hold & 0xFF))
            payload.append(UInt8(gap >> 8))
            payload.append(UInt8(gap & 0xFF))
            payload.append(1)
            payload.append(key)
        }
        let parsed = try KrCodec.parse7901Macros(payload)
        #expect(parsed.count == 1)
        #expect(parsed[0].macroKey == KrConstants.keyM3)
        #expect(parsed[0].triggerMethod == 1)
        #expect(parsed[0].cycleMs == 800)
        #expect(parsed[0].steps.count == 5)
        #expect(parsed[0].steps[0].keys == [0xAD])
        #expect(parsed[0].steps[4].keys == [0xA0])

        let stepPkt = try KrCodec.build3ASetMacroStep(
            macroKey: KrConstants.keyM3,
            triggerMethod: 1,
            stepIndex: 0,
            holdMs: 200,
            gapMs: 600,
            keys: [0xAD],
            sn: 0x42
        )
        #expect(stepPkt == [11, 0x3A, 0x03, 0x01, 0x00, 0x00, 0xC8, 0x02, 0x58, 0xAD, 0x42])
        // Reject >10-key step instead of silently truncating
        #expect(throws: KrProtocolError.self) {
            _ = try KrCodec.build3ASetMacroStep(
                macroKey: KrConstants.keyM3,
                triggerMethod: 1,
                stepIndex: 0,
                holdMs: 100,
                gapMs: 50,
                keys: Array(repeating: 0xA0, count: 12),
                sn: 0x42
            )
        }
        let cycPkt = KrCodec.build8001SetMacroCycle(slot: 0x03, macroKey: KrConstants.keyM3, cycleMs: 800, sn: 0x43)
        #expect(cycPkt == [0x0A, 0x80, 0x01, 0x03, 0x03, 0x00, 0x00, 0x03, 0x20, 0x43])

        // KR5 lossless preflight gate: reject truncated 3x3 remap, >10-key macro, 255-page ceiling,
        // non-gamepad legacy M3 groups, or near-254B tables with hidden truncated stick group swaps
        func make20Slots(m3: KrRemapSlotEntry, swaps: [UInt8] = []) -> [KrRemapSlotEntry] {
            let others: [UInt8] = [
                0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9,
                0xAA, 0xAB, 0xAC, 0xD1, 0xD2, 0xD3, 0xD4, 0x01, 0x02,
            ]
            var out = others.map { KrRemapSlotEntry(srcKr: $0, groups: [KrRemapGroup(groupType: 0x00, codes: [$0])]) }
            out.append(m3)
            for sg in swaps {
                out.append(KrRemapSlotEntry(srcKr: sg, groups: [KrRemapGroup(groupType: 0x00, codes: [0xD0])]))
            }
            return out
        }

        let full3x3 = KrRemapSlotEntry(srcKr: KrConstants.keyM3, groups: [
            KrRemapGroup(groupType: 0x00, codes: [0xA0, 0xA1, 0xA2]),
            KrRemapGroup(groupType: 0x01, codes: [0x01, 0x02, 0x03]),
            KrRemapGroup(groupType: 0x02, codes: [0x04, 0x05, 0x06]),
        ])
        let trunc2x3 = KrRemapSlotEntry(srcKr: KrConstants.keyM3, groups: [
            KrRemapGroup(groupType: 0x00, codes: [0xA0, 0xA1, 0xA2]),
            KrRemapGroup(groupType: 0x01, codes: [0x01, 0x02, 0x03]),
        ])
        let full3x3Table = make20Slots(m3: full3x3)
        #expect(throws: KrProtocolError.self) {
            try KrCodec.validateKR5M3Restorable(full6C11Entries: full3x3Table, single6C12M3: trunc2x3, m3Macro: nil, macroTotalPages: 1, fwCaps: KrCodec.capsRequiredForMacroWrite)
        }
        #expect(throws: KrProtocolError.self) {
            try KrCodec.validateKR5M3Restorable(full6C11Entries: full3x3Table, single6C12M3: full3x3, m3Macro: nil, macroTotalPages: 1, fwCaps: KrCodec.capsRequiredForMacroWrite)
        }
        let emptyM3 = KrRemapSlotEntry(srcKr: KrConstants.keyM3, groups: [])
        let emptyM3Table = make20Slots(m3: emptyM3)
        let macro12k = KrMacroSlotSummary(
            macroKey: KrConstants.keyM3,
            triggerMethod: 1,
            cycleMs: 800,
            steps: [KrMacroStep(index: 0, holdMs: 100, gapMs: 50, keys: Array(repeating: 0xA0, count: 12))]
        )
        #expect(throws: KrProtocolError.self) {
            try KrCodec.validateKR5M3Restorable(full6C11Entries: emptyM3Table, single6C12M3: emptyM3, m3Macro: macro12k, macroTotalPages: 2, fwCaps: KrCodec.capsRequiredForMacroWrite)
        }
        #expect(throws: KrProtocolError.self) {
            try KrCodec.validateKR5M3Restorable(full6C11Entries: emptyM3Table, single6C12M3: emptyM3, m3Macro: parsed[0], macroTotalPages: 255, fwCaps: KrCodec.capsRequiredForMacroWrite)
        }
        #expect(throws: KrProtocolError.self) {
            try KrCodec.validateKR5M3Restorable(full6C11Entries: emptyM3Table, single6C12M3: emptyM3, m3Macro: parsed[0], macroTotalPages: 254, fwCaps: KrCodec.capsRequiredForMacroWrite)
        }
        // Old firmware (`0x53/13` unsupported -> caps=0) MUST reject BEFORE write even when
        // m3Macro appears nil (older 1024B 0x79/01 can omit M3 when M1/M2 are populated)!
        #expect(KrCodec.parse5313Caps([0x06, 0x53, 0x13, 0x00, 0x04, 0x11]) == 0)
        #expect(KrCodec.parse5313Caps([0x08, 0x53, 0x13, 0x00, 0x00, 0x03, 0x00, 0x11]) == KrCodec.capsRequiredForMacroWrite)
        #expect(throws: KrProtocolError.self) {
            try KrCodec.validateKR5M3Restorable(full6C11Entries: emptyM3Table, single6C12M3: emptyM3, m3Macro: parsed[0], macroTotalPages: 110, fwCaps: 0)
        }
        #expect(throws: KrProtocolError.self) {
            try KrCodec.validateKR5M3Restorable(full6C11Entries: emptyM3Table, single6C12M3: emptyM3, m3Macro: nil, macroTotalPages: 74, fwCaps: 0)
        }
        // Oversized 253B table with only 1/3 stick swaps visible (2nd swap possibly truncated >254B) MUST reject!
        let bigM3 = KrRemapSlotEntry(srcKr: KrConstants.keyM3, groups: [
            KrRemapGroup(groupType: 0x00, codes: [0xA0, 0xA1, 0xA2, 0xA3]),
            KrRemapGroup(groupType: 0x00, codes: [0xA4, 0xA5]),
        ])
        var oversized253: [KrRemapSlotEntry] = []
        for idx in 0..<19 {
            let grps = idx < 8
                ? [KrRemapGroup(groupType: 0x00, codes: [0xA0, 0xA1, 0xA2, 0xA3]),
                   KrRemapGroup(groupType: 0x00, codes: [0xA4, 0xA5, 0xA6])]
                : [KrRemapGroup(groupType: 0x00, codes: [0xA0, 0xA1, 0xA2, 0xA3]),
                   KrRemapGroup(groupType: 0x00, codes: [0xA4, 0xA5])]
            oversized253.append(KrRemapSlotEntry(srcKr: UInt8(0xA0 + idx), groups: grps))
        }
        oversized253.append(bigM3)
        oversized253.append(KrRemapSlotEntry(srcKr: 0xD0, groups: [KrRemapGroup(groupType: 0x00, codes: [0xE0])]))
        #expect(throws: KrProtocolError.self) {
            try KrCodec.validateKR5M3Restorable(full6C11Entries: oversized253, single6C12M3: bigM3, m3Macro: nil, macroTotalPages: 1, fwCaps: KrCodec.capsRequiredForMacroWrite)
        }
        // Partial button table (<20 button slots) MUST reject!
        #expect(throws: KrProtocolError.self) {
            try KrCodec.validateKR5M3Restorable(full6C11Entries: [emptyM3], single6C12M3: emptyM3, m3Macro: nil, macroTotalPages: 1, fwCaps: KrCodec.capsRequiredForMacroWrite)
        }
        // New firmware (`caps=0x0003`) + 122-page macro or empty M3 passes preflight cleanly
        try KrCodec.validateKR5M3Restorable(full6C11Entries: emptyM3Table, single6C12M3: emptyM3, m3Macro: parsed[0], macroTotalPages: 122, fwCaps: KrCodec.capsRequiredForMacroWrite)
        try KrCodec.validateKR5M3Restorable(full6C11Entries: emptyM3Table, single6C12M3: emptyM3, m3Macro: nil, macroTotalPages: 1, fwCaps: KrCodec.capsRequiredForMacroWrite)
        // Atomic `0x2E` restore packet format & concurrent-edit detection (never falls back to destructive 0x3A!)
        #expect(KrCodec.build2EMacroTrigger(macroKey: KrConstants.keyM3, method: 1, sn: 0x55) == [0x07, 0x2E, 0x00, 0x00, 0x03, 0x01, 0x55])
        try KrCodec.verifyKR5MacroAfterAtomic2E(expected: parsed[0], actual: parsed[0])
        #expect(throws: KrProtocolError.self) {
            try KrCodec.verifyKR5MacroAfterAtomic2E(expected: parsed[0], actual: nil)
        }
        let concurrentEdit = KrMacroSlotSummary(
            macroKey: parsed[0].macroKey,
            triggerMethod: parsed[0].triggerMethod,
            cycleMs: 1800,
            steps: parsed[0].steps
        )
        do {
            try KrCodec.verifyKR5MacroAfterAtomic2E(expected: parsed[0], actual: concurrentEdit)
            Issue.record("expected concurrent edit error")
        } catch {
            #expect(error.localizedDescription.contains("concurrently"))
            #expect(error.localizedDescription.contains("refusing destructive 0x3A"))
        }
    }

    @Test func keyTestLifecycleNeverSwallowsExitFailureOrEnterTimeout() throws {
        let okVal = try KrCodec.combineKeyTestLifecycle(enterError: nil, bodyResult: Result<String, Error>.success("ok"), exitError: nil)
        #expect(okVal == "ok")
        // Exit failure MUST fail even when body passed (prevents PASS with device stuck in 0x02!)
        #expect(throws: KrProtocolError.self) {
            _ = try KrCodec.combineKeyTestLifecycle(
                enterError: nil,
                bodyResult: Result<String, Error>.success("ok"),
                exitError: KrBleError.timeout("exit timeout")
            )
        }
        // Enter failure + exit failure surfaces both
        do {
            _ = try KrCodec.combineKeyTestLifecycle(
                enterError: KrBleError.timeout("enter ack lost"),
                bodyResult: Result<String, Error>.failure(KrProtocolError.incompleteStream("skipped")),
                exitError: KrBleError.timeout("exit failed")
            )
            Issue.record("expected combined enter+exit error")
        } catch {
            #expect(error.localizedDescription.contains("exit cleanup"))
        }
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
            toolVersion: "1.0.1",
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

    @Test func mcpHttpParserAndAuthValidation() throws {
        let jsonBody = #"{"jsonrpc":"2.0","id":1,"method":"ping"}"#
        let raw = "POST /mcp?token=abc123 HTTP/1.1\r\nHost: 127.0.0.1:8765\r\nAuthorization: Bearer secret99\r\nContent-Length: \(jsonBody.utf8.count)\r\n\r\n\(jsonBody)"
        let fullData = Data(raw.utf8)

        // Truncated request must return .incomplete
        let partial = fullData.prefix(fullData.count - 5)
        #expect(McpHttpCodec.parseRequest(from: partial) == .incomplete)

        guard case .complete(let req, let consumed) = McpHttpCodec.parseRequest(from: fullData) else {
            Issue.record("Expected complete HTTP request")
            return
        }
        #expect(consumed == fullData.count)
        #expect(req.method == "POST")
        #expect(req.path == "/mcp")
        #expect(req.queryItems["token"] == "abc123")
        #expect(String(decoding: req.body, as: UTF8.self) == jsonBody)

        #expect(McpHttpCodec.isAuthorized(request: req, expectedToken: nil))
        #expect(McpHttpCodec.isAuthorized(request: req, expectedToken: "secret99"))
        #expect(McpHttpCodec.isAuthorized(request: req, expectedToken: "abc123"))
        #expect(!McpHttpCodec.isAuthorized(request: req, expectedToken: "wrong"))
    }

    @Test func mcpJsonRpcInitializeListCallAndNotification() async throws {
        // 1. initialize
        let initReq = Data(#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}"#.utf8)
        let (s1, _, b1) = await McpJsonRpcDispatcher.handle(body: initReq) { _, _ in
            McpToolResult(text: "unused")
        }
        #expect(s1 == 200)
        let initObj = try #require(try JSONSerialization.jsonObject(with: b1) as? [String: Any])
        let initRes = try #require(initObj["result"] as? [String: Any])
        #expect(initRes["protocolVersion"] as? String == McpProtocolSchema.protocolVersion)

        // 2. notification -> 202 Accepted
        let notifReq = Data(#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#.utf8)
        let (s2, _, b2) = await McpJsonRpcDispatcher.handle(body: notifReq) { _, _ in
            McpToolResult(text: "unused")
        }
        #expect(s2 == 202)
        #expect(b2.isEmpty)

        // 3. tools/list
        let listReq = Data(#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#.utf8)
        let (s3, _, b3) = await McpJsonRpcDispatcher.handle(body: listReq) { _, _ in
            McpToolResult(text: "unused")
        }
        #expect(s3 == 200)
        let listObj = try #require(try JSONSerialization.jsonObject(with: b3) as? [String: Any])
        let listRes = try #require(listObj["result"] as? [String: Any])
        let tools = try #require(listRes["tools"] as? [[String: Any]])
        let toolNames = Set(tools.compactMap { $0["name"] as? String })
        #expect(toolNames.count == 9)
        #expect(toolNames.contains("get_device_status"))
        #expect(toolNames.contains("play_haptic_pulse"))
        #expect(toolNames.contains("run_all_regression"))

        // 4. tools/call forwarding typed arguments
        let callReq = Data(#"{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"play_haptic_pulse","arguments":{"locality":"left_trigger","intensity":0.8,"duration_ms":250}}}"#.utf8)
        let (s4, _, b4) = await McpJsonRpcDispatcher.handle(body: callReq) { name, args in
            let loc = args.string("locality") ?? "none"
            let dur = args.int("duration_ms") ?? 0
            return McpToolResult(text: "\(name):\(loc):\(dur)")
        }
        #expect(s4 == 200)
        let callObj = try #require(try JSONSerialization.jsonObject(with: b4) as? [String: Any])
        let callRes = try #require(callObj["result"] as? [String: Any])
        let content = try #require(callRes["content"] as? [[String: Any]])
        #expect(content.first?["text"] as? String == "play_haptic_pulse:left_trigger:250")
        #expect(callRes["isError"] as? Bool == false)

        // 5. unknown method -> -32601
        let badReq = Data(#"{"jsonrpc":"2.0","id":4,"method":"unknown/op"}"#.utf8)
        let (_, _, b5) = await McpJsonRpcDispatcher.handle(body: badReq) { _, _ in
            McpToolResult(text: "unused")
        }
        let badObj = try #require(try JSONSerialization.jsonObject(with: b5) as? [String: Any])
        let errObj = try #require(badObj["error"] as? [String: Any])
        #expect(errObj["code"] as? Int == -32601)
    }

    @Test func mcpServerLoopbackRoundtrip() async throws {
        let (port, token, server) = await MainActor.run { () -> (UInt16, String, McpServer) in
            let gp = GamepadManager()
            let coord = RegressionCoordinator(gamepad: gp)
            let srv = McpServer(coordinator: coord)
            srv.start(port: 0)
            return (0, srv.authToken, srv)
        }
        _ = port

        // Wait up to 2s for NWListener to bind an ephemeral port
        var boundPort: UInt16 = 0
        for _ in 0..<40 {
            let ready = await MainActor.run { (server.isRunning, server.boundPort) }
            if ready.0 && ready.1 > 0 {
                boundPort = ready.1
                break
            }
            try await Task.sleep(nanoseconds: 50_000_000)
        }
        defer {
            Task { @MainActor in server.stop() }
        }
        #expect(boundPort > 0)

        // 1. GET /health
        let healthURL = URL(string: "http://127.0.0.1:\(boundPort)/health")!
        let (hData, hResp) = try await URLSession.shared.data(from: healthURL)
        #expect((hResp as? HTTPURLResponse)?.statusCode == 200)
        let hObj = try #require(try JSONSerialization.jsonObject(with: hData) as? [String: Any])
        #expect(hObj["ok"] as? Bool == true)
        #if os(iOS)
        let audioEnabled = await server.diagnosticAudio.isEnabled
        #expect(hObj["diagnostic_audio_playing"] as? Bool == audioEnabled)
        #endif

        // 2. Unauthenticated POST /mcp -> 401
        let mcpURL = URL(string: "http://127.0.0.1:\(boundPort)/mcp")!
        var unauthReq = URLRequest(url: mcpURL)
        unauthReq.httpMethod = "POST"
        unauthReq.httpBody = Data(#"{"jsonrpc":"2.0","id":1,"method":"ping"}"#.utf8)
        let (_, unauthResp) = try await URLSession.shared.data(for: unauthReq)
        #expect((unauthResp as? HTTPURLResponse)?.statusCode == 401)

        // 3. Authenticated POST /mcp tools/call get_device_status -> 200
        var authReq = URLRequest(url: mcpURL)
        authReq.httpMethod = "POST"
        authReq.setValue("application/json", forHTTPHeaderField: "Content-Type")
        authReq.setValue("Bearer \(token)", forHTTPHeaderField: "Authorization")
        authReq.httpBody = Data(#"{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"get_device_status","arguments":{}}}"#.utf8)
        let (callData, callResp) = try await URLSession.shared.data(for: authReq)
        #expect((callResp as? HTTPURLResponse)?.statusCode == 200)
        let callObj = try #require(try JSONSerialization.jsonObject(with: callData) as? [String: Any])
        let callRes = try #require(callObj["result"] as? [String: Any])
        #expect(callRes["isError"] as? Bool == false)
        let blocks = try #require(callRes["content"] as? [[String: Any]])
        let txt = try #require(blocks.first?["text"] as? String)
        #expect(txt.contains("product_category"))
    }

    @Test @MainActor func gc6RejectsRestGyroDriftAndSelectorAvoidsDualSenseMismatch() {
        // GC6 must fail when stationary gyro drifts even if gravity magnitude is 1.000g
        #expect(GamepadManager.evaluateGC6(gravityMagnitude: 1.000, peakGyroRad: 10.0).passed == false)
        #expect(GamepadManager.evaluateGC6(gravityMagnitude: 1.000, peakGyroRad: 0.03).passed == true)
        #expect(GamepadManager.evaluateGC6(gravityMagnitude: 0.400, peakGyroRad: 0.01).passed == false)

        // Multi-controller selection ignores DualSense and picks the Pro2-HD-compatible pad
        let ds = ControllerCandidate(vendorName: "DualSense Wireless Controller", productCategory: "DualSense")
        let pro = ControllerCandidate(vendorName: "Pro Controller", productCategory: "Nintendo Switch Pro Controller")
        let xb = ControllerCandidate(vendorName: "Xbox Wireless Controller", productCategory: "Xbox One")

        #expect(GamepadManager.selectControllerIndex(candidates: [ds, pro]) == .selected(1))
        #expect(GamepadManager.selectControllerIndex(candidates: [ds, xb]) == .selected(1))
        if case .ambiguous = GamepadManager.selectControllerIndex(candidates: [ds]) {
            // expected: do not silently evaluate DualSense into a Mobapad report
        } else {
            Issue.record("Expected ambiguous/mismatch when only DualSense is connected")
        }
        if case .ambiguous = GamepadManager.selectControllerIndex(candidates: [pro, xb]) {
            // expected: refuse ambiguous multiple compatible controllers without explicit preference
        } else {
            Issue.record("Expected ambiguous when two compatible controllers are connected")
        }
        #expect(GamepadManager.selectControllerIndex(candidates: [pro, xb], preferredName: "Xbox") == .selected(1))
    }
}
