// SPDX-License-Identifier: GPL-3.0-or-later
// GCController, GCMotion (6-axis IMU), Battery, Polling Rate & CoreHaptics 4-Motor Engine.

import CoreHaptics
import Foundation
import GameController

public struct StickSweepTracker: Equatable, Sendable {
    public private(set) var sectorsHit: UInt8 = 0
    public private(set) var maxRadius: Double = 0.0

    public init() {}

    public mutating func sample(x: Float, y: Float) {
        let dx = Double(x)
        let dy = Double(y)
        let r = hypot(dx, dy)
        if r > maxRadius {
            maxRadius = r
        }
        guard r >= 0.72 else { return }
        var angle = atan2(dy, dx)
        if angle < 0 { angle += 2.0 * Double.pi }
        let sector = Int((angle / (2.0 * Double.pi)) * 8.0) & 7
        sectorsHit |= UInt8(1 << sector)
    }

    public var completedSectors: Int {
        sectorsHit.nonzeroBitCount
    }

    public var isFullCircle: Bool {
        sectorsHit == 0xFF && maxRadius >= 0.85
    }

    public mutating func reset() {
        sectorsHit = 0
        maxRadius = 0
    }
}

public enum HapticLocalityKind: String, CaseIterable, Identifiable, Sendable {
    case defaultAll = "Default"
    case leftHandle = "Left Grip"
    case rightHandle = "Right Grip"
    case leftTrigger = "Left Trigger"
    case rightTrigger = "Right Trigger"

    public var id: String { rawValue }

    public var gcLocality: GCHapticsLocality {
        switch self {
        case .defaultAll: return .default
        case .leftHandle: return .leftHandle
        case .rightHandle: return .rightHandle
        case .leftTrigger: return .leftTrigger
        case .rightTrigger: return .rightTrigger
        }
    }
}

public struct LiveGamepadSnapshot: Equatable, Sendable {
    public var connected: Bool = false
    public var vendorName: String = "No Controller"
    public var productCategory: String = "-"
    public var batteryPct: Int? = nil
    public var batteryStateText: String = "N/A"
    public var hasMotion: Bool = false
    public var supportedHaptics: [HapticLocalityKind] = []

    public var lx: Float = 0
    public var ly: Float = 0
    public var rx: Float = 0
    public var ry: Float = 0
    public var lt: Float = 0
    public var rt: Float = 0
    public var pressedButtons: Set<String> = []
    public var testedButtons: Set<String> = []
    public var leftSweep = StickSweepTracker()
    public var rightSweep = StickSweepTracker()

    public var gravity: (Double, Double, Double) = (0, 0, 0)
    public var rotationRate: (Double, Double, Double) = (0, 0, 0)
    public var gravityMagnitude: Double {
        sqrt(gravity.0 * gravity.0 + gravity.1 * gravity.1 + gravity.2 * gravity.2)
    }
    public var peakGyroRad: Double {
        max(abs(rotationRate.0), max(abs(rotationRate.1), abs(rotationRate.2)))
    }

    public var pollingHz: Double = 0

    public static func == (lhs: LiveGamepadSnapshot, rhs: LiveGamepadSnapshot) -> Bool {
        lhs.connected == rhs.connected &&
        lhs.vendorName == rhs.vendorName &&
        lhs.productCategory == rhs.productCategory &&
        lhs.batteryPct == rhs.batteryPct &&
        lhs.batteryStateText == rhs.batteryStateText &&
        lhs.hasMotion == rhs.hasMotion &&
        lhs.supportedHaptics == rhs.supportedHaptics &&
        lhs.lx == rhs.lx && lhs.ly == rhs.ly &&
        lhs.rx == rhs.rx && lhs.ry == rhs.ry &&
        lhs.lt == rhs.lt && lhs.rt == rhs.rt &&
        lhs.pressedButtons == rhs.pressedButtons &&
        lhs.testedButtons == rhs.testedButtons &&
        lhs.leftSweep == rhs.leftSweep &&
        lhs.rightSweep == rhs.rightSweep &&
        lhs.gravity.0 == rhs.gravity.0 &&
        lhs.gravity.1 == rhs.gravity.1 &&
        lhs.gravity.2 == rhs.gravity.2 &&
        lhs.rotationRate.0 == rhs.rotationRate.0 &&
        lhs.rotationRate.1 == rhs.rotationRate.1 &&
        lhs.rotationRate.2 == rhs.rotationRate.2 &&
        lhs.pollingHz == rhs.pollingHz
    }
}

public struct ControllerCandidate: Equatable, Sendable {
    public let vendorName: String
    public let productCategory: String

    public init(vendorName: String, productCategory: String) {
        self.vendorName = vendorName
        self.productCategory = productCategory
    }
}

public enum ControllerSelectionResult: Equatable, Sendable {
    case selected(Int)
    case none
    case ambiguous(String)
}

@MainActor
public final class GamepadManager: ObservableObject {
    @Published public private(set) var snapshot = LiveGamepadSnapshot()
    @Published public private(set) var availableControllers: [String] = []
    @Published public private(set) var selectionWarning: String? = nil
    @Published public var preferredControllerName: String? = nil

    public static let gc6MaxRestGyroRad: Double = 0.50

    public static func evaluateGC6(gravityMagnitude: Double, peakGyroRad: Double) -> (passed: Bool, detail: String) {
        guard gravityMagnitude >= 0.75 && gravityMagnitude <= 1.25 else {
            return (
                false,
                String(format: "Gravity magnitude %.3fg outside 0.75..1.25g (keep controller still or check IMU)", gravityMagnitude)
            )
        }
        guard peakGyroRad <= gc6MaxRestGyroRad else {
            return (
                false,
                String(format: "Rest gyro drift %.3f rad/s exceeds %.2f rad/s limit (keep controller still or check IMU)", peakGyroRad, gc6MaxRestGyroRad)
            )
        }
        return (
            true,
            String(format: "|G|=%.3fg peakGyro=%.3f rad/s", gravityMagnitude, peakGyroRad)
        )
    }

    public static func selectControllerIndex(
        candidates: [ControllerCandidate],
        preferredName: String? = nil
    ) -> ControllerSelectionResult {
        guard !candidates.isEmpty else { return .none }
        let names = candidates.map { $0.vendorName.isEmpty ? $0.productCategory : $0.vendorName }

        if let pref = preferredName?.trimmingCharacters(in: .whitespacesAndNewlines), !pref.isEmpty {
            let needle = pref.lowercased()
            let hits = candidates.enumerated().compactMap { idx, cand -> Int? in
                let hay = "\(cand.vendorName) \(cand.productCategory)".lowercased()
                return hay.contains(needle) ? idx : nil
            }
            if hits.count == 1 { return .selected(hits[0]) }
            if hits.count > 1 {
                let list = hits.map { names[$0] }.joined(separator: ", ")
                return .ambiguous("Multiple controllers match '\(pref)' (\(list)); disconnect extra controllers.")
            }
            return .ambiguous("Preferred controller '\(pref)' not found (connected: \(names.joined(separator: ", "))).")
        }

        let excluded = ["dualsense", "dualshock", "joy-con", "stadia", "luna"]
        let expected = ["pro controller", "mobapad", "chitu", "xbox"]
        let compat = candidates.enumerated().compactMap { idx, cand -> Int? in
            let hay = "\(cand.vendorName) \(cand.productCategory)".lowercased()
            if excluded.contains(where: { hay.contains($0) }) { return nil }
            return expected.contains(where: { hay.contains($0) }) ? idx : nil
        }
        if compat.count == 1 {
            return .selected(compat[0])
        }
        if compat.count > 1 {
            let list = compat.map { names[$0] }.joined(separator: ", ")
            return .ambiguous("Multiple Switch Pro / Xbox controllers connected (\(list)); disconnect extra controllers to avoid mixed reports.")
        }
        return .ambiguous("No Switch Pro / Xbox controller found (connected: \(names.joined(separator: ", "))). Disconnect unrelated controllers to avoid mixed reports.")
    }

    public static let standardButtonOrder: [String] = [
        "A", "B", "X", "Y",
        "Up", "Down", "Left", "Right",
        "L", "R", "ZL", "ZR",
        "L3", "R3",
        "Minus", "Plus", "Home", "Share",
    ]

    private var activeController: GCController?
    private var engines: [HapticLocalityKind: CHHapticEngine] = [:]
    private var pollTimer: Timer?
    private var inputEventsWindow: Int = 0
    private var lastHzWindowDate = Date()

    public init() {
        NotificationCenter.default.addObserver(
            self,
            selector: #selector(handleControllerChanged),
            name: .GCControllerDidConnect,
            object: nil
        )
        NotificationCenter.default.addObserver(
            self,
            selector: #selector(handleControllerChanged),
            name: .GCControllerDidDisconnect,
            object: nil
        )
        GCController.startWirelessControllerDiscovery {}
        refreshControllers()
        startPollingTimer()
    }

    deinit {
        pollTimer?.invalidate()
        NotificationCenter.default.removeObserver(self)
    }

    @objc private func handleControllerChanged(_ note: Notification) {
        Task { @MainActor in
            self.refreshControllers()
        }
    }

    public func refreshControllers() {
        let ctrls = GCController.controllers()
        availableControllers = ctrls.map { $0.vendorName ?? $0.productCategory }
        let cands = ctrls.map {
            ControllerCandidate(vendorName: $0.vendorName ?? "", productCategory: $0.productCategory)
        }
        switch Self.selectControllerIndex(candidates: cands, preferredName: preferredControllerName) {
        case .selected(let idx):
            selectionWarning = nil
            attach(controller: ctrls[idx])
        case .none:
            selectionWarning = nil
            detachController()
        case .ambiguous(let msg):
            selectionWarning = msg
            detachController()
        }
    }

    public func resetInteractiveTracking() {
        snapshot.testedButtons.removeAll()
        snapshot.leftSweep.reset()
        snapshot.rightSweep.reset()
    }

    private func detachController() {
        stopAllHaptics()
        activeController = nil
        snapshot = LiveGamepadSnapshot()
    }

    private func attach(controller: GCController) {
        if activeController === controller {
            updateStaticMetadata(controller)
            return
        }
        stopAllHaptics()
        activeController = controller
        snapshot = LiveGamepadSnapshot()
        updateStaticMetadata(controller)

        if let motion = controller.motion {
            motion.sensorsActive = true
        }
        if let gp = controller.extendedGamepad {
            gp.valueChangedHandler = { [weak self] _, _ in
                Task { @MainActor in
                    self?.inputEventsWindow += 1
                    self?.sampleNow()
                }
            }
        }
        sampleNow()
    }

    private func updateStaticMetadata(_ c: GCController) {
        snapshot.connected = true
        snapshot.vendorName = c.vendorName ?? "Unknown Controller"
        snapshot.productCategory = c.productCategory
        snapshot.hasMotion = (c.motion != nil)
        if let h = c.haptics {
            snapshot.supportedHaptics = HapticLocalityKind.allCases.filter {
                h.supportedLocalities.contains($0.gcLocality)
            }
        } else {
            snapshot.supportedHaptics = []
        }
        updateBattery(c)
    }

    private func updateBattery(_ c: GCController) {
        guard let bat = c.battery else {
            snapshot.batteryPct = nil
            snapshot.batteryStateText = "N/A"
            return
        }
        snapshot.batteryPct = Int((bat.batteryLevel * 100.0).rounded())
        switch bat.batteryState {
        case .discharging: snapshot.batteryStateText = "Discharging"
        case .charging: snapshot.batteryStateText = "Charging"
        case .full: snapshot.batteryStateText = "Full"
        default: snapshot.batteryStateText = "Unknown"
        }
    }

    private func startPollingTimer() {
        pollTimer?.invalidate()
        pollTimer = Timer.scheduledTimer(withTimeInterval: 1.0 / 60.0, repeats: true) { [weak self] _ in
            Task { @MainActor in
                self?.sampleNow()
            }
        }
    }

    public func sampleNow() {
        guard let c = activeController else { return }
        updateBattery(c)

        let now = Date()
        let dt = now.timeIntervalSince(lastHzWindowDate)
        if dt >= 0.5 {
            snapshot.pollingHz = Double(inputEventsWindow) / dt
            inputEventsWindow = 0
            lastHzWindowDate = now
        }

        if let gp = c.extendedGamepad {
            snapshot.lx = gp.leftThumbstick.xAxis.value
            snapshot.ly = gp.leftThumbstick.yAxis.value
            snapshot.rx = gp.rightThumbstick.xAxis.value
            snapshot.ry = gp.rightThumbstick.yAxis.value
            snapshot.lt = gp.leftTrigger.value
            snapshot.rt = gp.rightTrigger.value
            snapshot.leftSweep.sample(x: snapshot.lx, y: snapshot.ly)
            snapshot.rightSweep.sample(x: snapshot.rx, y: snapshot.ry)

            var pressed: Set<String> = []
            if gp.buttonA.isPressed { pressed.insert("A") }
            if gp.buttonB.isPressed { pressed.insert("B") }
            if gp.buttonX.isPressed { pressed.insert("X") }
            if gp.buttonY.isPressed { pressed.insert("Y") }
            if gp.dpad.up.isPressed { pressed.insert("Up") }
            if gp.dpad.down.isPressed { pressed.insert("Down") }
            if gp.dpad.left.isPressed { pressed.insert("Left") }
            if gp.dpad.right.isPressed { pressed.insert("Right") }
            if gp.leftShoulder.isPressed { pressed.insert("L") }
            if gp.rightShoulder.isPressed { pressed.insert("R") }
            if gp.leftTrigger.isPressed || gp.leftTrigger.value > 0.3 { pressed.insert("ZL") }
            if gp.rightTrigger.isPressed || gp.rightTrigger.value > 0.3 { pressed.insert("ZR") }
            if gp.leftThumbstickButton?.isPressed == true { pressed.insert("L3") }
            if gp.rightThumbstickButton?.isPressed == true { pressed.insert("R3") }
            if gp.buttonOptions?.isPressed == true { pressed.insert("Minus") }
            if gp.buttonMenu.isPressed { pressed.insert("Plus") }
            if gp.buttonHome?.isPressed == true { pressed.insert("Home") }
            if let share = c.physicalInputProfile.buttons[GCInputButtonShare], share.isPressed {
                pressed.insert("Share")
            }
            snapshot.pressedButtons = pressed
            snapshot.testedButtons.formUnion(pressed)
        }

        if let m = c.motion {
            snapshot.gravity = (m.gravity.x, m.gravity.y, m.gravity.z)
            snapshot.rotationRate = (m.rotationRate.x, m.rotationRate.y, m.rotationRate.z)
        }
    }

    public func playHapticPulse(
        locality: HapticLocalityKind,
        intensity: Float = 0.75,
        sharpness: Float = 0.5,
        durationSeconds: TimeInterval = 0.22
    ) throws {
        guard let c = activeController, let haptics = c.haptics else {
            throw NSError(domain: "ChituHaptics", code: 1, userInfo: [NSLocalizedDescriptionKey: "Controller does not expose CoreHaptics"])
        }
        guard haptics.supportedLocalities.contains(locality.gcLocality) else {
            throw NSError(domain: "ChituHaptics", code: 2, userInfo: [NSLocalizedDescriptionKey: "Locality \(locality.rawValue) unsupported by this controller"])
        }
        let engine: CHHapticEngine
        if let existing = engines[locality] {
            engine = existing
        } else {
            guard let created = haptics.createEngine(withLocality: locality.gcLocality) else {
                throw NSError(domain: "ChituHaptics", code: 3, userInfo: [NSLocalizedDescriptionKey: "Failed to create CHHapticEngine for \(locality.rawValue)"])
            }
            try created.start()
            engines[locality] = created
            engine = created
        }
        try? engine.start()
        let ev = CHHapticEvent(
            eventType: .hapticContinuous,
            parameters: [
                CHHapticEventParameter(parameterID: .hapticIntensity, value: max(0.05, min(1.0, intensity))),
                CHHapticEventParameter(parameterID: .hapticSharpness, value: max(0.0, min(1.0, sharpness))),
            ],
            relativeTime: 0,
            duration: durationSeconds
        )
        let pattern = try CHHapticPattern(events: [ev], parameters: [])
        let player = try engine.makePlayer(with: pattern)
        try player.start(atTime: CHHapticTimeImmediate)
    }

    public func stopAllHaptics() {
        for (_, eng) in engines {
            eng.stop(completionHandler: nil)
        }
        engines.removeAll()
    }

    /// Runs automated GC1..GC7 acceptance suite on the currently connected Apple GCController.
    public func runAutomatedSuite() async -> SuiteReport {
        refreshControllers()
        guard let c = activeController else {
            var rpt = SuiteReport(suite: "apple_gc", transport: "GCController (None)")
            rpt.recordFail(
                id: "GC1",
                title: "GCController Discovery",
                detail: selectionWarning ?? "No controller connected. Pair Switch Pro, Xbox BT, or Xbox BLE in iOS Settings -> Bluetooth first.",
                durationMs: 0
            )
            return rpt
        }

        let name = c.vendorName ?? c.productCategory
        let transport = "GCController (\(name) / \(c.productCategory))"
        var rpt = SuiteReport(suite: "apple_gc", transport: transport)

        // GC1: Discovery & ExtendedGamepad Profile
        let hasExt = (c.extendedGamepad != nil)
        let locs = snapshot.supportedHaptics.map(\.rawValue).joined(separator: ",")
        if hasExt {
            rpt.recordPass(
                id: "GC1",
                title: "GCController ExtendedGamepad Profile",
                detail: "name=\(name), category=\(c.productCategory), motion=\(c.motion != nil), haptics=[\(locs)]",
                durationMs: 1
            )
        } else {
            rpt.recordFail(id: "GC1", title: "GCController ExtendedGamepad Profile", detail: "Missing extendedGamepad profile", durationMs: 1)
        }

        // GC2: Battery Service
        if let pct = snapshot.batteryPct, (0...100).contains(pct) {
            rpt.recordPass(
                id: "GC2",
                title: "Controller Battery Telemetry",
                detail: "battery=\(pct)% state=\(snapshot.batteryStateText)",
                durationMs: 1
            )
        } else {
            rpt.recordSkip(id: "GC2", title: "Controller Battery Telemetry", detail: "GCDeviceBattery not exposed in current mode")
        }

        // GC3: Rest State & Stick Centering
        let tRest = Date()
        sampleNow()
        let maxStick = max(max(abs(snapshot.lx), abs(snapshot.ly)), max(abs(snapshot.rx), abs(snapshot.ry)))
        let restMs = UInt64(max(1, Date().timeIntervalSince(tRest) * 1000.0))
        if maxStick <= 0.15 && snapshot.pressedButtons.isEmpty {
            rpt.recordPass(
                id: "GC3",
                title: "Stick Rest Center & Zero Stuck Buttons",
                detail: String(format: "L=(%.2f,%.2f) R=(%.2f,%.2f) buttons=0", snapshot.lx, snapshot.ly, snapshot.rx, snapshot.ry),
                durationMs: restMs
            )
        } else {
            rpt.recordFail(
                id: "GC3",
                title: "Stick Rest Center & Zero Stuck Buttons",
                detail: String(format: "maxStick=%.2f pressed=%@", maxStick, snapshot.pressedButtons.sorted().joined(separator: ",")),
                durationMs: restMs
            )
        }

        // GC4: CoreHaptics Grip Rumble
        let tGrip = Date()
        let gripLocalities: [HapticLocalityKind] = snapshot.supportedHaptics.contains(.leftHandle) && snapshot.supportedHaptics.contains(.rightHandle)
            ? [.leftHandle, .rightHandle]
            : (snapshot.supportedHaptics.contains(.defaultAll) ? [.defaultAll] : [])
        if gripLocalities.isEmpty {
            rpt.recordSkip(id: "GC4", title: "CoreHaptics Grip Rumble", detail: "No grip haptic locality exposed")
        } else {
            do {
                for loc in gripLocalities {
                    try playHapticPulse(locality: loc, intensity: 0.70, sharpness: loc == .leftHandle ? 0.25 : 0.75, durationSeconds: 0.18)
                    try await Task.sleep(nanoseconds: 230_000_000)
                }
                rpt.recordPass(
                    id: "GC4",
                    title: "CoreHaptics Grip Rumble",
                    detail: "Played 180ms pulses on [\(gripLocalities.map(\.rawValue).joined(separator: ", "))]",
                    durationMs: UInt64(max(1, Date().timeIntervalSince(tGrip) * 1000.0))
                )
            } catch {
                rpt.recordFail(
                    id: "GC4",
                    title: "CoreHaptics Grip Rumble",
                    detail: error.localizedDescription,
                    durationMs: UInt64(max(1, Date().timeIntervalSince(tGrip) * 1000.0))
                )
            }
        }

        // GC5: CoreHaptics Trigger Rumble (Xbox Series BLE 045E:0B13 4-motor verification!)
        let tTrig = Date()
        let hasTrig = snapshot.supportedHaptics.contains(.leftTrigger) && snapshot.supportedHaptics.contains(.rightTrigger)
        if !hasTrig {
            rpt.recordSkip(id: "GC5", title: "CoreHaptics Trigger Rumble (LT/RT)", detail: "Controller does not expose trigger haptic localities")
        } else {
            do {
                try playHapticPulse(locality: .leftTrigger, intensity: 0.75, sharpness: 0.85, durationSeconds: 0.18)
                try await Task.sleep(nanoseconds: 230_000_000)
                try playHapticPulse(locality: .rightTrigger, intensity: 0.75, sharpness: 0.85, durationSeconds: 0.18)
                try await Task.sleep(nanoseconds: 200_000_000)
                rpt.recordPass(
                    id: "GC5",
                    title: "CoreHaptics Trigger Rumble (LT/RT)",
                    detail: "Played 180ms independent LT + RT trigger impulse pulses",
                    durationMs: UInt64(max(1, Date().timeIntervalSince(tTrig) * 1000.0))
                )
            } catch {
                rpt.recordFail(
                    id: "GC5",
                    title: "CoreHaptics Trigger Rumble (LT/RT)",
                    detail: error.localizedDescription,
                    durationMs: UInt64(max(1, Date().timeIntervalSince(tTrig) * 1000.0))
                )
            }
        }

        // GC6: 6-Axis IMU (GCMotion)
        let tImu = Date()
        if let motion = c.motion {
            motion.sensorsActive = true
            try? await Task.sleep(nanoseconds: 200_000_000)
            sampleNow()
            let gMag = snapshot.gravityMagnitude
            let gyro = snapshot.peakGyroRad
            let ms = UInt64(max(1, Date().timeIntervalSince(tImu) * 1000.0))
            let verdict = Self.evaluateGC6(gravityMagnitude: gMag, peakGyroRad: gyro)
            if verdict.passed {
                rpt.recordPass(
                    id: "GC6",
                    title: "6-Axis IMU (GCMotion) Gravity & Gyro",
                    detail: String(format: "|G|=%.3fg G=(%.2f,%.2f,%.2f) peakGyro=%.3f rad/s", gMag, snapshot.gravity.0, snapshot.gravity.1, snapshot.gravity.2, gyro),
                    durationMs: ms
                )
            } else {
                rpt.recordFail(
                    id: "GC6",
                    title: "6-Axis IMU (GCMotion) Gravity & Gyro",
                    detail: verdict.detail,
                    durationMs: ms
                )
            }
        } else {
            rpt.recordSkip(id: "GC6", title: "6-Axis IMU (GCMotion) Gravity & Gyro", detail: "GCMotion not exposed in current mode (expected for Xbox BT/BLE)")
        }

        // GC7: Interactive Coverage Snapshot
        let btns = snapshot.testedButtons.count
        let lSec = snapshot.leftSweep.completedSectors
        let rSec = snapshot.rightSweep.completedSectors
        if btns > 0 || lSec > 0 || rSec > 0 {
            rpt.recordPass(
                id: "GC7",
                title: "Interactive Input & Stick Sweep Coverage",
                detail: "testedButtons=\(btns)/\(Self.standardButtonOrder.count), L-sweep=\(lSec)/8, R-sweep=\(rSec)/8, lastRate=\(String(format: "%.1f", snapshot.pollingHz))Hz",
                durationMs: 1
            )
        } else {
            rpt.recordSkip(
                id: "GC7",
                title: "Interactive Input & Stick Sweep Coverage",
                detail: "Use Live Input tab to test buttons & 360° stick sweep before exporting final report"
            )
        }

        return rpt
    }
}
