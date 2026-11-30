// SPDX-License-Identifier: GPL-3.0-or-later
// CoreBluetooth async client & KR1..KR8 automated suite for Mobapad-Pro2-HD (0xFF00).

import CoreBluetooth
import Foundation

public enum KrBleError: Error, LocalizedError {
    case bluetoothUnavailable(String)
    case deviceNotFound(String)
    case characteristicMissing(String)
    case timeout(String)
    case disconnected

    public var errorDescription: String? {
        switch self {
        case .bluetoothUnavailable(let s): return "Bluetooth unavailable: \(s)"
        case .deviceNotFound(let s): return s
        case .characteristicMissing(let s): return s
        case .timeout(let s): return s
        case .disconnected: return "BLE peripheral disconnected"
        }
    }
}

public final class KrBleClient: NSObject, CBCentralManagerDelegate, CBPeripheralDelegate, @unchecked Sendable {
    private let queue = DispatchQueue(label: "com.chitupro2.regress.ble")
    private var central: CBCentralManager!
    private var peripheral: CBPeripheral?
    private var txChar: CBCharacteristic?
    private var rxChar: CBCharacteristic?
    private var sn: UInt8 = 1

    private var readyCont: CheckedContinuation<Void, Error>?
    private var connectCont: CheckedContinuation<String, Error>?
    private var rxQueue: [[UInt8]] = []
    private var rxWaiter: CheckedContinuation<[UInt8]?, Error>?
    private var targetName: String = KrConstants.bleDefaultName
    private var logHandler: ((String) -> Void)?
    private var discoveredById: [UUID: (peripheral: CBPeripheral, name: String, hasFF00: Bool)] = [:]
    private var scanSelectScheduled: Bool = false

    public override init() {
        super.init()
        central = CBCentralManager(delegate: self, queue: queue)
    }

    public func setLogHandler(_ handler: @escaping (String) -> Void) {
        queue.async { [weak self] in
            self?.logHandler = handler
        }
    }

    private func log(_ msg: String) {
        logHandler?(msg)
    }

    public func nextSN() -> UInt8 {
        let v = sn
        sn = sn == 255 ? 1 : (sn &+ 1)
        return v
    }

    public func connect(name: String = KrConstants.bleDefaultName, timeoutSeconds: Double = 8.0) async throws -> String {
        try await waitPoweredOn(timeoutSeconds: 4.0)
        return try await withThrowingTaskGroup(of: String.self) { group in
            group.addTask {
                try await self.scanAndSetup(name: name)
            }
            group.addTask {
                try await Task.sleep(nanoseconds: UInt64(timeoutSeconds * 1_000_000_000))
                self.cancelPendingConnect(with: KrBleError.deviceNotFound(
                    "BLE peripheral matching `\(name)` (service 0xFF00) not found within \(Int(timeoutSeconds))s"
                ))
                throw KrBleError.deviceNotFound(
                    "BLE peripheral matching `\(name)` (service 0xFF00) not found within \(Int(timeoutSeconds))s"
                )
            }
            let first = try await group.next()!
            group.cancelAll()
            return first
        }
    }

    public func disconnect() {
        queue.async { [weak self] in
            guard let self else { return }
            self.central.stopScan()
            if let p = self.peripheral {
                self.central.cancelPeripheralConnection(p)
            }
            self.peripheral = nil
            self.txChar = nil
            self.rxChar = nil
            self.rxQueue.removeAll()
        }
    }

    public func sendRaw(_ bytes: [UInt8]) throws {
        var sendError: Error?
        queue.sync {
            guard let p = peripheral, let tx = txChar else {
                sendError = KrBleError.disconnected
                return
            }
            let writeType: CBCharacteristicWriteType = tx.properties.contains(.writeWithoutResponse)
                ? .withoutResponse
                : .withResponse
            p.writeValue(Data(bytes), for: tx, type: writeType)
        }
        if let err = sendError {
            throw err
        }
    }

    public func recvOne(timeoutMs: UInt64) async throws -> [UInt8]? {
        return try await withThrowingTaskGroup(of: [UInt8]?.self) { group in
            group.addTask {
                try await self.popNextPacket()
            }
            group.addTask {
                try await Task.sleep(nanoseconds: timeoutMs * 1_000_000)
                self.cancelRxWaiterWithNil()
                return nil
            }
            let res = try await group.next() ?? nil
            group.cancelAll()
            return res
        }
    }

    public func transact(
        _ req: [UInt8],
        expectCmd: UInt8,
        expectSub: UInt8?,
        timeoutMs: UInt64 = 1500
    ) async throws -> [UInt8] {
        queue.sync { rxQueue.removeAll() }
        try sendRaw(req)
        let deadline = Date().addingTimeInterval(Double(timeoutMs) / 1000.0)
        while Date() < deadline {
            let remMs = max(50, UInt64(deadline.timeIntervalSinceNow * 1000.0))
            if let pkt = try await recvOne(timeoutMs: remMs) {
                if pkt.count >= 2 && pkt[1] == expectCmd {
                    if let sub = expectSub {
                        if pkt.count >= 3 && pkt[2] == sub {
                            return pkt
                        }
                    } else {
                        return pkt
                    }
                }
            }
        }
        let subDesc = expectSub.map { String(format: "0x%02X", $0) } ?? "any"
        throw KrBleError.timeout(String(format: "timed out waiting for kr reply cmd=0x%02X sub=%@", expectCmd, subDesc))
    }

    public func runKrSuite(readOnly: Bool, name: String = KrConstants.bleDefaultName) async -> SuiteReport {
        var rpt = SuiteReport(suite: "kr", transport: "CoreBluetooth BLE (\(name) 0xFF00)")
        let tConn = Date()
        do {
            let devName = try await connect(name: name, timeoutSeconds: 8.0)
            rpt.recordPass(
                id: "KR1",
                title: "Mobapad kr BLE GATT Connect",
                detail: "Connected to \(devName) (0xFF00 / FF01 / FF02)",
                durationMs: elapsedMs(since: tConn)
            )
        } catch {
            rpt.recordFail(
                id: "KR1",
                title: "Mobapad kr BLE GATT Connect",
                detail: error.localizedDescription,
                durationMs: elapsedMs(since: tConn)
            )
            disconnect()
            return rpt
        }

        defer { disconnect() }

        // KR2: 0x84/01 version + 0x76 status/MAC
        await runAsyncCheck(&rpt, id: "KR2", title: "Version (0x84/01) & Status/MAC (0x76)") {
            let rVer = try await self.transact([0x05, 0x84, 0x01, 0x03, self.nextSN()], expectCmd: 0x84, expectSub: 0x01)
            let ver = try KrCodec.parse8401Version(rVer)
            guard ver.project == [0x56, 0x21, 0x15] else {
                throw KrProtocolError.unexpectedReply("unexpected project \(ver.projectHex)")
            }
            guard ver.hwId == [0x01, 0x13, 0xA0] else {
                throw KrProtocolError.unexpectedReply("unexpected HW ID \(ver.hwIdHex)")
            }
            let rSt = try await self.transact([0x04, 0x76, 0x00, self.nextSN()], expectCmd: 0x76, expectSub: nil)
            let st = try KrCodec.parse76Status(rSt)
            guard st.batteryPct <= 100 else {
                throw KrProtocolError.unexpectedReply("invalid battery \(st.batteryPct)%")
            }
            let fwStr = String(format: "%u.%02X", ver.fwMajor, ver.fwMinor)
            return "CFW v\(fwStr) proj=\(ver.projectHex) hw=\(ver.hwIdHex) bat=\(st.batteryPct)% MAC=\(st.macString)"
        }

        // KR3: 0x77/08 11-chunk 142B full profile dump
        await runAsyncCheck(&rpt, id: "KR3", title: "Full Profile Dump (0x77/08 142B)") {
            self.queue.sync { self.rxQueue.removeAll() }
            try self.sendRaw([0x05, 0x77, 0x08, 0x03, self.nextSN()])
            var reasm = KrPagedSubReassembler(cmd: 0x77, sub: 0x08)
            let deadline = Date().addingTimeInterval(3.0)
            var fullPayload: [UInt8]?
            while Date() < deadline {
                let remMs = max(50, UInt64(deadline.timeIntervalSinceNow * 1000.0))
                if let pkt = try await self.recvOne(timeoutMs: remMs), let done = try reasm.feed(pkt) {
                    fullPayload = done
                    break
                }
            }
            guard let payload = fullPayload else {
                throw KrProtocolError.incompleteStream("incomplete 0x77/08 11-chunk dump")
            }
            let s = try KrCodec.parse7708Profile(payload)
            return "142B/11-chunk OK: vib=(\(s.vibLeftPct)%,\(s.vibRightPct)%), motion_6axis=\(s.motionSw6Axis), map_model=\(s.motionMapModel)"
        }

        // KR4: 0x6C/11 8-page 20-key remap dump
        var kr4Entries: [KrRemapSlotEntry]?
        await runAsyncCheck(&rpt, id: "KR4", title: "20-Key Remap Table Dump (0x6C/11)") {
            self.queue.sync { self.rxQueue.removeAll() }
            try self.sendRaw([0x05, 0x6C, 0x11, 0x03, self.nextSN()])
            var reasm = KrPagedSlot13Reassembler(cmd: 0x6C, sub: 0x11)
            let deadline = Date().addingTimeInterval(3.0)
            var fullPayload: [UInt8]?
            while Date() < deadline {
                let remMs = max(50, UInt64(deadline.timeIntervalSinceNow * 1000.0))
                if let pkt = try await self.recvOne(timeoutMs: remMs), let done = try reasm.feed(pkt) {
                    fullPayload = done
                    break
                }
            }
            guard let payload = fullPayload else {
                throw KrProtocolError.incompleteStream("incomplete 0x6C/11 8-page remap dump")
            }
            let entries = try KrCodec.parse6C11Entries(payload)
            guard entries.count >= 20 else {
                throw KrProtocolError.unexpectedReply("expected >=20 remap slots, got \(entries.count)")
            }
            kr4Entries = entries
            return "\(payload.count)B reassembled, \(entries.count) remap slots parsed cleanly"
        }

        if readOnly {
            rpt.recordSkip(id: "KR5", title: "M3 Multi-Key Remap Write+Restore (0x6C/10,12)", detail: "Read-Only mode enabled")
            rpt.recordSkip(id: "KR6", title: "Stick Deadzone Write+Restore (0x3F/1D,1E)", detail: "Read-Only mode enabled")
            rpt.recordSkip(id: "KR7", title: "Sleep Timer Write+Restore (0x33/01,32/01)", detail: "Read-Only mode enabled")
        } else {
            // KR5: M3 write + readback + guaranteed restore (with lossless preflight gate!)
            let kr5Start = Date()
            do {
                guard let fullEntries = kr4Entries else {
                    rpt.recordSkip(
                        id: "KR5",
                        title: "M3 Multi-Key Remap Write+Restore (0x6C/10,12)",
                        detail: "Skipped destructive M3 write because KR4 0x6C/11 backup table was unavailable"
                    )
                    throw CancellationError()
                }
                let fwCaps = await self.query5313Caps()
                let origRaw = try await self.transact([0x06, 0x6C, 0x12, 0x00, KrConstants.keyM3, self.nextSN()], expectCmd: 0x6C, expectSub: 0x12)
                let orig = try KrCodec.parse6C12Single(origRaw, expectedSrc: KrConstants.keyM3)
                let (origMacros, origMacroPages) = try await self.query7901Macros()
                let origM3Macro = origMacros.first(where: { $0.macroKey == KrConstants.keyM3 })

                do {
                    try KrCodec.validateKR5M3Restorable(
                        full6C11Entries: fullEntries,
                        single6C12M3: orig,
                        m3Macro: origM3Macro,
                        macroTotalPages: origMacroPages,
                        fwCaps: fwCaps
                    )
                } catch {
                    rpt.recordSkip(
                        id: "KR5",
                        title: "M3 Multi-Key Remap Write+Restore (0x6C/10,12)",
                        detail: "Protected existing M3 config (no write issued): \(error.localizedDescription)"
                    )
                    throw CancellationError()
                }

                let testEntry = KrRemapSlotEntry(srcKr: KrConstants.keyM3, groups: [KrRemapGroup(groupType: 0x00, codes: [0xA4, 0xA7])])
                var writeError: Error?
                do {
                    let wack = try await self.transact(KrCodec.build6C10Set(slot: 0x00, entry: testEntry, sn: self.nextSN()), expectCmd: 0x6C, expectSub: 0x10)
                    guard wack.count >= 5, wack[4] == 0x00 else {
                        throw KrProtocolError.unexpectedReply(
                            String(format: "M3 0x6C/10 test write rejected with status 0x%02X", wack.count >= 5 ? wack[4] : 0xFF)
                        )
                    }
                    let rbRaw = try await self.transact([0x06, 0x6C, 0x12, 0x00, KrConstants.keyM3, self.nextSN()], expectCmd: 0x6C, expectSub: 0x12)
                    let rb = try KrCodec.parse6C12Single(rbRaw, expectedSrc: KrConstants.keyM3)
                    if rb != testEntry {
                        throw KrProtocolError.unexpectedReply("M3 remap readback mismatch")
                    }
                } catch {
                    writeError = error
                }

                // ALWAYS restore original M3 remap AND original M3 macro independently with retries
                var remapRestoreError: Error?
                do {
                    let rack = try await self.transactRetry(
                        attempts: 3,
                        build: { sn in KrCodec.build6C10Set(slot: 0x00, entry: orig, sn: sn) },
                        expectCmd: 0x6C,
                        expectSub: 0x10
                    )
                    guard rack.count >= 5, rack[4] == 0x00 else {
                        throw KrProtocolError.unexpectedReply(
                            String(format: "M3 0x6C/10 restore rejected with status 0x%02X", rack.count >= 5 ? rack[4] : 0xFF)
                        )
                    }
                    let vrRaw = try await self.transactRetry(
                        attempts: 3,
                        build: { sn in [0x06, 0x6C, 0x12, 0x00, KrConstants.keyM3, sn] },
                        expectCmd: 0x6C,
                        expectSub: 0x12
                    )
                    let vr = try KrCodec.parse6C12Single(vrRaw, expectedSrc: KrConstants.keyM3)
                    guard vr == orig else {
                        throw KrProtocolError.unexpectedReply("failed to restore original M3 remap")
                    }
                } catch {
                    remapRestoreError = error
                }

                var macroRestoreError: Error?
                if let m = origM3Macro {
                    do {
                        // Use ONLY atomic single-packet `0x2E` re-enable (touches enabled flag only;
                        // NEVER wipes steps[0..79] like `0x3A` step 0 does!) with 3x idempotent retry.
                        let ack2e = try await self.transactRetry(
                            attempts: 3,
                            build: { sn in KrCodec.build2EMacroTrigger(macroKey: KrConstants.keyM3, method: m.triggerMethod, sn: sn) },
                            expectCmd: 0x2E,
                            expectSub: nil
                        )
                        guard ack2e.count >= 3, ack2e[2] == 0x00 else {
                            throw KrProtocolError.unexpectedReply(
                                String(format: "M3 0x2E atomic restore rejected with status 0x%02X", ack2e.count >= 3 ? ack2e[2] : 0xFF)
                            )
                        }
                        var afterAtomic: [KrMacroSlotSummary]?
                        var lastReadErr: Error = KrProtocolError.incompleteStream("0x79/01 readback failed")
                        for _ in 0..<2 {
                            do {
                                let (res, _) = try await self.query7901Macros()
                                afterAtomic = res
                                break
                            } catch {
                                lastReadErr = error
                            }
                        }
                        guard let macrosAfter = afterAtomic else {
                            throw lastReadErr
                        }
                        try KrCodec.verifyKR5MacroAfterAtomic2E(
                            expected: m,
                            actual: macrosAfter.first(where: { $0.macroKey == KrConstants.keyM3 })
                        )
                    } catch {
                        macroRestoreError = error
                    }
                }

                let restoreErr: Error?
                switch (remapRestoreError, macroRestoreError) {
                case (nil, nil):
                    restoreErr = nil
                case (let e?, nil):
                    restoreErr = e
                case (nil, let e?):
                    restoreErr = e
                case (let e1?, let e2?):
                    restoreErr = KrProtocolError.unexpectedReply(
                        "remap restore failed (\(e1.localizedDescription)) AND macro restore failed (\(e2.localizedDescription))"
                    )
                }
                switch (writeError, restoreErr) {
                case (nil, nil):
                    break
                case (nil, let re?):
                    throw re
                case (let we?, nil):
                    throw we
                case (let we?, let re?):
                    throw KrProtocolError.unexpectedReply(
                        "M3 test write failed (\(we.localizedDescription)) AND restore failed (\(re.localizedDescription))"
                    )
                }
                let ms = UInt64(max(0, Date().timeIntervalSince(kr5Start) * 1000.0))
                rpt.recordPass(
                    id: "KR5",
                    title: "M3 Multi-Key Remap Write+Restore (0x6C/10,12)",
                    detail: "M3 write [0xA4,0xA7] -> readback OK -> restored (\(orig.groups.count) remap grp, \(origM3Macro?.steps.count ?? 0) macro steps)",
                    durationMs: ms
                )
            } catch is CancellationError {
                // Already recorded as SKIP cleanly above
            } catch {
                let ms = UInt64(max(0, Date().timeIntervalSince(kr5Start) * 1000.0))
                rpt.recordFail(
                    id: "KR5",
                    title: "M3 Multi-Key Remap Write+Restore (0x6C/10,12)",
                    detail: error.localizedDescription,
                    durationMs: ms
                )
            }

            // KR6: Stick deadzone write + readback + guaranteed restore
            await runAsyncCheck(&rpt, id: "KR6", title: "Stick Deadzone Write+Restore (0x3F/1D,1E)") {
                let origRaw = try await self.transact([0x05, 0x3F, 0x1E, 0x00, self.nextSN()], expectCmd: 0x3F, expectSub: 0x1E)
                guard origRaw.count >= 9 else {
                    throw KrProtocolError.unexpectedReply("short 0x3F/1E reply")
                }
                let origIn = origRaw[4]
                let origOut = origRaw[5]
                let testIn: UInt8 = origIn == 0 ? 0 : (origIn == 7 ? 9 : 7)
                let testOut: UInt8 = origOut == 95 ? 92 : 95
                var writeError: Error?
                do {
                    _ = try await self.transact([0x07, 0x3F, 0x1D, 0x00, testIn, testOut, self.nextSN()], expectCmd: 0x3F, expectSub: 0x1D)
                    let rb = try await self.transact([0x05, 0x3F, 0x1E, 0x00, self.nextSN()], expectCmd: 0x3F, expectSub: 0x1E)
                    guard rb.count >= 9, rb[4] == testIn, rb[5] == testOut else {
                        throw KrProtocolError.unexpectedReply("deadzone readback mismatch")
                    }
                } catch {
                    writeError = error
                }
                var restoreError: Error?
                do {
                    _ = try await self.transactRetry(
                        attempts: 3,
                        build: { sn in [0x07, 0x3F, 0x1D, 0x00, origIn, origOut, sn] },
                        expectCmd: 0x3F,
                        expectSub: 0x1D
                    )
                    let vr = try await self.transactRetry(
                        attempts: 3,
                        build: { sn in [0x05, 0x3F, 0x1E, 0x00, sn] },
                        expectCmd: 0x3F,
                        expectSub: 0x1E
                    )
                    guard vr.count >= 9, vr[4] == origIn, vr[5] == origOut else {
                        throw KrProtocolError.unexpectedReply("failed to restore stick deadzone")
                    }
                } catch {
                    restoreError = error
                }
                switch (writeError, restoreError) {
                case (nil, nil): break
                case (nil, let re?): throw re
                case (let we?, nil): throw we
                case (let we?, let re?):
                    throw KrProtocolError.unexpectedReply("deadzone write failed (\(we.localizedDescription)) AND restore failed (\(re.localizedDescription))")
                }
                return "L-stick DZ (\(origIn),\(origOut)) -> (\(testIn),\(testOut)) -> restored (\(origIn),\(origOut))"
            }

            // KR7: Sleep timer write + readback + guaranteed restore
            await runAsyncCheck(&rpt, id: "KR7", title: "Sleep Timer Write+Restore (0x33/01,32/01)") {
                let origRaw = try await self.transact([0x05, 0x32, 0x01, 0x00, self.nextSN()], expectCmd: 0x32, expectSub: 0x01)
                guard origRaw.count >= 6 else {
                    throw KrProtocolError.unexpectedReply("short 0x32/01 reply")
                }
                let origMins = origRaw[4]
                let testMins: UInt8 = origMins == 15 ? 20 : 15
                var writeError: Error?
                do {
                    _ = try await self.transact([0x06, 0x33, 0x01, 0x00, testMins, self.nextSN()], expectCmd: 0x33, expectSub: 0x01)
                    let rb = try await self.transact([0x05, 0x32, 0x01, 0x00, self.nextSN()], expectCmd: 0x32, expectSub: 0x01)
                    guard rb.count >= 6, rb[4] == testMins else {
                        throw KrProtocolError.unexpectedReply("sleep timer readback mismatch")
                    }
                } catch {
                    writeError = error
                }
                var restoreError: Error?
                do {
                    _ = try await self.transactRetry(
                        attempts: 3,
                        build: { sn in [0x06, 0x33, 0x01, 0x00, origMins, sn] },
                        expectCmd: 0x33,
                        expectSub: 0x01
                    )
                    let vr = try await self.transactRetry(
                        attempts: 3,
                        build: { sn in [0x05, 0x32, 0x01, 0x00, sn] },
                        expectCmd: 0x32,
                        expectSub: 0x01
                    )
                    guard vr.count >= 6, vr[4] == origMins else {
                        throw KrProtocolError.unexpectedReply("failed to restore sleep timer")
                    }
                } catch {
                    restoreError = error
                }
                switch (writeError, restoreError) {
                case (nil, nil): break
                case (nil, let re?): throw re
                case (let we?, nil): throw we
                case (let we?, let re?):
                    throw KrProtocolError.unexpectedReply("sleep timer write failed (\(we.localizedDescription)) AND restore failed (\(re.localizedDescription))")
                }
                return "Sleep timer \(origMins)m -> \(testMins)m -> restored \(origMins)m"
            }
        }

        // KR8: Charging Dock Auto-Standby query (read-only 0x84/0B)
        await runAsyncCheck(&rpt, id: "KR8", title: "Charging Dock Auto-Wake Query (0x84/0B)") {
            let reply = try await self.transact([0x05, 0x84, 0x0B, 0x03, self.nextSN()], expectCmd: 0x84, expectSub: 0x0B)
            let enabled = try KrCodec.parse840BDockWake(reply)
            return "dock_wake=\(enabled ? "ON (0x01)" : "OFF (0x00)")"
        }

        // KR9: Macro Readback (0x79/01) & Key Test Mode Telemetry (0x01/02 -> 0x07 -> 0x01/04)
        await runAsyncCheck(&rpt, id: "KR9", title: "Macro Readback (0x79/01) & Key Test Telemetry (0x07)") {
            let (macros, _) = try await self.query7901Macros()
            let macroDesc = macros.isEmpty
                ? "0 active macros"
                : macros.map { "\(KrCodec.keyName($0.macroKey)):\($0.steps.count)steps" }.joined(separator: ",")

            var enterError: Error?
            do {
                _ = try await self.transact([0x04, 0x01, 0x02, self.nextSN()], expectCmd: 0x01, expectSub: nil)
            } catch {
                enterError = error
            }

            let bodyResult: Result<KrTestModeKeyEvent, Error>
            if enterError == nil {
                do {
                    var found: KrTestModeKeyEvent?
                    let dl = Date().addingTimeInterval(1.5)
                    while Date() < dl {
                        let remMs = max(50, UInt64(dl.timeIntervalSinceNow * 1000.0))
                        if let pkt = try await self.recvOne(timeoutMs: remMs), pkt.count >= 2, pkt[1] == 0x07 {
                            found = try KrCodec.parse07TestKeyEvent(pkt)
                            break
                        }
                    }
                    if let ev = found {
                        bodyResult = .success(ev)
                    } else {
                        bodyResult = .failure(KrProtocolError.incompleteStream("timed out waiting for 0x07 Key Test packet"))
                    }
                } catch {
                    bodyResult = .failure(error)
                }
            } else {
                bodyResult = .failure(KrProtocolError.incompleteStream("skipped 0x07 wait because enter failed"))
            }

            // ALWAYS exit Key Test mode (`0x01 0x04`) even if enter ACK timed out, and NEVER swallow exit failure!
            var exitError: Error?
            do {
                try await self.exitKeyTestMode()
            } catch {
                exitError = error
            }

            let ev = try KrCodec.combineKeyTestLifecycle(
                enterError: enterError,
                bodyResult: bodyResult,
                exitError: exitError
            )
            try KrCodec.validate07IdleEvent(ev)
            return String(
                format: "0x79/01 [%@], 0x07 idle OK sticks=(0x%02X,0x%02X,0x%02X,0x%02X) keys=%@",
                macroDesc, ev.lx, ev.ly, ev.rx, ev.ry, ev.keyNames.description
            )
        }

        return rpt
    }

    // MARK: - Internal Async Bridges

    private func query5313Caps() async -> UInt16 {
        do {
            let pkt = try await self.transact([0x05, 0x53, 0x13, 0x00, self.nextSN()], expectCmd: 0x53, expectSub: 0x13)
            return KrCodec.parse5313Caps(pkt)
        } catch {
            return 0
        }
    }

    private func transactRetry(
        attempts: Int,
        build: (UInt8) throws -> [UInt8],
        expectCmd: UInt8,
        expectSub: UInt8?,
        timeoutMs: UInt64 = 1500
    ) async throws -> [UInt8] {
        var lastError: Error = KrBleError.timeout("no attempts executed")
        for _ in 0..<max(1, attempts) {
            let pkt = try build(self.nextSN())
            do {
                return try await self.transact(pkt, expectCmd: expectCmd, expectSub: expectSub, timeoutMs: timeoutMs)
            } catch {
                lastError = error
            }
        }
        throw lastError
    }

    private func exitKeyTestMode() async throws {
        let ack = try await self.transactRetry(
            attempts: 2,
            build: { sn in [0x04, 0x01, 0x04, sn] },
            expectCmd: 0x01,
            expectSub: nil
        )
        guard ack.count >= 3, ack[2] == 0x00 else {
            throw KrProtocolError.unexpectedReply(
                String(format: "0x01 0x04 exit rejected with status 0x%02X", ack.count >= 3 ? ack[2] : 0xFF)
            )
        }
    }

    private func query7901Macros() async throws -> ([KrMacroSlotSummary], UInt8) {
        self.queue.sync { self.rxQueue.removeAll() }
        try self.sendRaw([0x05, 0x79, 0x01, 0x03, self.nextSN()])
        var reasm = KrPagedSubReassembler(cmd: 0x79, sub: 0x01)
        let deadline = Date().addingTimeInterval(8.0)
        var payload: [UInt8]?
        while Date() < deadline {
            let remMs = max(50, UInt64(deadline.timeIntervalSinceNow * 1000.0))
            if let pkt = try await self.recvOne(timeoutMs: remMs), let done = try reasm.feed(pkt) {
                payload = done
                break
            }
        }
        guard let bytes = payload else {
            throw KrProtocolError.incompleteStream("incomplete 0x79/01 macro dump")
        }
        return (try KrCodec.parse7901Macros(bytes), reasm.totalPages ?? 1)
    }

    private func waitPoweredOn(timeoutSeconds: Double) async throws {
        try await withThrowingTaskGroup(of: Void.self) { group in
            group.addTask {
                try await withCheckedThrowingContinuation { (cont: CheckedContinuation<Void, Error>) in
                    self.queue.async {
                        switch self.central.state {
                        case .poweredOn:
                            cont.resume()
                        case .unauthorized:
                            cont.resume(throwing: KrBleError.bluetoothUnavailable("Bluetooth permission denied"))
                        case .unsupported:
                            cont.resume(throwing: KrBleError.bluetoothUnavailable("BLE unsupported on this device"))
                        case .poweredOff:
                            cont.resume(throwing: KrBleError.bluetoothUnavailable("Bluetooth is turned off"))
                        default:
                            self.readyCont = cont
                        }
                    }
                }
            }
            group.addTask {
                try await Task.sleep(nanoseconds: UInt64(timeoutSeconds * 1_000_000_000))
                self.queue.async {
                    if let c = self.readyCont {
                        self.readyCont = nil
                        c.resume(throwing: KrBleError.bluetoothUnavailable("timed out waiting for Bluetooth power-on"))
                    }
                }
                throw KrBleError.bluetoothUnavailable("timed out waiting for Bluetooth power-on")
            }
            try await group.next()
            group.cancelAll()
        }
    }

    /// Strict BLE peripheral name matcher: when `targetName` is non-empty, requires the device name
    /// to match `targetName` (never hijacked by another same-brand or 0xFF00 controller on the bench).
    public static func matchesTarget(deviceName: String, hasFF00: Bool, targetName: String) -> Bool {
        let needle = targetName.trimmingCharacters(in: .whitespacesAndNewlines)
        if !needle.isEmpty {
            return deviceName.localizedCaseInsensitiveContains(needle)
        }
        return deviceName.localizedCaseInsensitiveContains("mobapad") || hasFF00
    }

    /// Selects a single unambiguous candidate index among BLE peripherals matching `targetName`.
    public static func selectCandidateIndex(
        candidates: [(name: String, hasFF00: Bool)],
        targetName: String
    ) throws -> Int? {
        let needle = targetName.trimmingCharacters(in: .whitespacesAndNewlines)
        let matches = candidates.indices.filter { idx in
            matchesTarget(
                deviceName: candidates[idx].name,
                hasFF00: candidates[idx].hasFF00,
                targetName: targetName
            )
        }
        if matches.isEmpty {
            return nil
        }
        if matches.count == 1 {
            return matches[0]
        }
        if !needle.isEmpty {
            let exact = matches.filter { candidates[$0].name.caseInsensitiveCompare(needle) == .orderedSame }
            if exact.count == 1 {
                return exact[0]
            }
        }
        let desc = matches.map { candidates[$0].name.isEmpty ? "<unnamed>" : candidates[$0].name }.joined(separator: ", ")
        throw KrBleError.deviceNotFound(
            "ambiguous BLE match for '\(targetName)': \(matches.count) controllers (\(desc)); specify an exact device name or power off extra controllers"
        )
    }

    private func scanAndSetup(name: String) async throws -> String {
        try await withCheckedThrowingContinuation { cont in
            queue.async {
                self.targetName = name
                self.connectCont = cont
                self.peripheral = nil
                self.txChar = nil
                self.rxChar = nil
                self.rxQueue.removeAll()
                self.discoveredById.removeAll()
                self.scanSelectScheduled = false
                self.log("Checking connected & advertising BLE peripherals for \(name) / 0xFF00...")
                let svc = CBUUID(string: KrConstants.serviceUUIDString)
                let connected = self.central.retrieveConnectedPeripherals(withServices: [svc])
                let connMeta = connected.map { (name: $0.name ?? "", hasFF00: true) }
                do {
                    if let idx = try Self.selectCandidateIndex(candidates: connMeta, targetName: name) {
                        let existing = connected[idx]
                        self.log("Reusing already-connected BLE peripheral: \(existing.name ?? existing.identifier.uuidString)")
                        self.peripheral = existing
                        existing.delegate = self
                        self.central.connect(existing, options: nil)
                        return
                    }
                } catch {
                    self.connectCont = nil
                    cont.resume(throwing: error)
                    return
                }
                self.central.scanForPeripherals(withServices: [svc], options: [CBCentralManagerScanOptionAllowDuplicatesKey: false])
                // Also scan unfiltered in case peripheral advertises name without 0xFF00 in primary ADV
                self.queue.asyncAfter(deadline: .now() + 1.5) { [weak self] in
                    guard let self, self.peripheral == nil, self.connectCont != nil else { return }
                    self.central.scanForPeripherals(withServices: nil, options: [CBCentralManagerScanOptionAllowDuplicatesKey: false])
                }
            }
        }
    }

    private func cancelPendingConnect(with error: Error) {
        queue.async {
            self.central.stopScan()
            if let cont = self.connectCont {
                self.connectCont = nil
                cont.resume(throwing: error)
            }
        }
    }

    private func popNextPacket() async throws -> [UInt8]? {
        try await withCheckedThrowingContinuation { cont in
            queue.async {
                if !self.rxQueue.isEmpty {
                    let pkt = self.rxQueue.removeFirst()
                    cont.resume(returning: pkt)
                } else {
                    self.rxWaiter = cont
                }
            }
        }
    }

    private func cancelRxWaiterWithNil() {
        queue.async {
            if let w = self.rxWaiter {
                self.rxWaiter = nil
                w.resume(returning: nil)
            }
        }
    }

    private func elapsedMs(since start: Date) -> UInt64 {
        UInt64(max(0, Date().timeIntervalSince(start) * 1000.0))
    }

    private func runAsyncCheck(
        _ rpt: inout SuiteReport,
        id: String,
        title: String,
        body: () async throws -> String
    ) async {
        let t0 = Date()
        do {
            let detail = try await body()
            rpt.recordPass(id: id, title: title, detail: detail, durationMs: elapsedMs(since: t0))
        } catch {
            rpt.recordFail(id: id, title: title, detail: error.localizedDescription, durationMs: elapsedMs(since: t0))
        }
    }

    // MARK: - CBCentralManagerDelegate

    public func centralManagerDidUpdateState(_ central: CBCentralManager) {
        guard let cont = readyCont else { return }
        switch central.state {
        case .poweredOn:
            readyCont = nil
            cont.resume()
        case .unauthorized:
            readyCont = nil
            cont.resume(throwing: KrBleError.bluetoothUnavailable("Bluetooth permission denied"))
        case .unsupported:
            readyCont = nil
            cont.resume(throwing: KrBleError.bluetoothUnavailable("BLE unsupported"))
        case .poweredOff:
            readyCont = nil
            cont.resume(throwing: KrBleError.bluetoothUnavailable("Bluetooth powered off"))
        default:
            break
        }
    }

    public func centralManager(
        _ central: CBCentralManager,
        didDiscover peripheral: CBPeripheral,
        advertisementData: [String: Any],
        rssi RSSI: NSNumber
    ) {
        guard self.peripheral == nil, connectCont != nil else { return }
        let advName = (advertisementData[CBAdvertisementDataLocalNameKey] as? String) ?? peripheral.name ?? ""
        let advSvcs = (advertisementData[CBAdvertisementDataServiceUUIDsKey] as? [CBUUID]) ?? []
        let hasFF00 = advSvcs.contains { $0.uuidString.uppercased().contains("FF00") }
        guard Self.matchesTarget(deviceName: advName, hasFF00: hasFF00, targetName: targetName) else {
            return
        }
        discoveredById[peripheral.identifier] = (peripheral: peripheral, name: advName, hasFF00: hasFF00)
        if !scanSelectScheduled {
            scanSelectScheduled = true
            // Brief 0.6 s collection window so co-located controllers on a test bench are detected for ambiguity
            queue.asyncAfter(deadline: .now() + 0.6) { [weak self] in
                guard let self, self.peripheral == nil, let cont = self.connectCont else { return }
                let list = Array(self.discoveredById.values)
                let meta = list.map { (name: $0.name, hasFF00: $0.hasFF00) }
                do {
                    guard let idx = try Self.selectCandidateIndex(candidates: meta, targetName: self.targetName) else {
                        self.scanSelectScheduled = false
                        return
                    }
                    let chosen = list[idx]
                    self.log("Found BLE device: \(chosen.name.isEmpty ? chosen.peripheral.identifier.uuidString : chosen.name)")
                    self.peripheral = chosen.peripheral
                    chosen.peripheral.delegate = self
                    self.central.stopScan()
                    self.central.connect(chosen.peripheral, options: nil)
                } catch {
                    self.central.stopScan()
                    self.connectCont = nil
                    cont.resume(throwing: error)
                }
            }
        }
    }

    public func centralManager(_ central: CBCentralManager, didConnect peripheral: CBPeripheral) {
        log("Connected to \(peripheral.name ?? targetName), discovering 0xFF00...")
        peripheral.discoverServices([CBUUID(string: KrConstants.serviceUUIDString)])
    }

    public func centralManager(_ central: CBCentralManager, didFailToConnect peripheral: CBPeripheral, error: Error?) {
        if let cont = connectCont {
            connectCont = nil
            cont.resume(throwing: error ?? KrBleError.disconnected)
        }
    }

    public func centralManager(_ central: CBCentralManager, didDisconnectPeripheral peripheral: CBPeripheral, error: Error?) {
        if let w = rxWaiter {
            rxWaiter = nil
            w.resume(throwing: KrBleError.disconnected)
        }
    }

    // MARK: - CBPeripheralDelegate

    public func peripheral(_ peripheral: CBPeripheral, didDiscoverServices error: Error?) {
        if let error {
            cancelPendingConnect(with: error)
            return
        }
        guard let svc = peripheral.services?.first(where: { $0.uuid.uuidString.uppercased().contains("FF00") }) else {
            cancelPendingConnect(with: KrBleError.characteristicMissing("Service 0xFF00 not found"))
            return
        }
        peripheral.discoverCharacteristics([
            CBUUID(string: KrConstants.txFF01UUIDString),
            CBUUID(string: KrConstants.rxFF02UUIDString),
        ], for: svc)
    }

    public func peripheral(_ peripheral: CBPeripheral, didDiscoverCharacteristicsFor service: CBService, error: Error?) {
        if let error {
            cancelPendingConnect(with: error)
            return
        }
        for c in service.characteristics ?? [] {
            let u = c.uuid.uuidString.uppercased()
            if u.contains("FF01") {
                txChar = c
            } else if u.contains("FF02") {
                rxChar = c
            }
        }
        guard let rx = rxChar, txChar != nil else {
            cancelPendingConnect(with: KrBleError.characteristicMissing("Missing 0xFF01 or 0xFF02 characteristic"))
            return
        }
        peripheral.setNotifyValue(true, for: rx)
    }

    public func peripheral(_ peripheral: CBPeripheral, didUpdateNotificationStateFor characteristic: CBCharacteristic, error: Error?) {
        if let error {
            cancelPendingConnect(with: error)
            return
        }
        if characteristic.isNotifying, let cont = connectCont {
            connectCont = nil
            cont.resume(returning: peripheral.name ?? targetName)
        }
    }

    public func peripheral(_ peripheral: CBPeripheral, didUpdateValueFor characteristic: CBCharacteristic, error: Error?) {
        guard error == nil, let data = characteristic.value, !data.isEmpty else { return }
        let pkt = [UInt8](data)
        if let w = rxWaiter {
            rxWaiter = nil
            w.resume(returning: pkt)
        } else {
            rxQueue.append(pkt)
        }
    }
}
