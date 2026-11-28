// SPDX-License-Identifier: GPL-3.0-or-later
// Adaptive SwiftUI views for Controller Overview, Live Input/IMU, 4-Motor Haptics, BLE kr, and Export.

#if canImport(ChituRegressCore)
import ChituRegressCore
#endif
import SwiftUI

struct RootView: View {
    @ObservedObject var gamepad: GamepadManager
    @ObservedObject var coordinator: RegressionCoordinator

    var body: some View {
        TabView {
            OverviewTab(gamepad: gamepad, coordinator: coordinator)
                .tabItem { Label("验收总览", systemImage: "checkmark.shield") }

            LiveInputTab(gamepad: gamepad)
                .tabItem { Label("输入与体感", systemImage: "gamecontroller") }

            HapticsTab(gamepad: gamepad)
                .tabItem { Label("震动测试", systemImage: "waveform") }

            BleKrTab(coordinator: coordinator)
                .tabItem { Label("BLE kr", systemImage: "dot.radiowaves.left.and.right") }

            ExportTab(coordinator: coordinator)
                .tabItem { Label("导出报告", systemImage: "square.and.arrow.up") }
        }
    }
}

// MARK: - Tab 1: Overview & One-Tap Regression

private struct OverviewTab: View {
    @ObservedObject var gamepad: GamepadManager
    @ObservedObject var coordinator: RegressionCoordinator

    var body: some View {
        NavigationStack {
            List {
                Section("当前连接手柄") {
                    HStack {
                        Image(systemName: gamepad.snapshot.connected ? "gamecontroller.fill" : "gamecontroller")
                            .foregroundStyle(gamepad.snapshot.connected ? .green : .secondary)
                            .font(.title2)
                        VStack(alignment: .leading, spacing: 2) {
                            Text(gamepad.snapshot.vendorName).font(.headline)
                            Text(gamepad.snapshot.productCategory)
                                .font(.caption)
                                .foregroundStyle(.secondary)
                        }
                        Spacer()
                        if let pct = gamepad.snapshot.batteryPct {
                            Label("\(pct)%", systemImage: "battery.100")
                                .font(.subheadline.monospacedDigit())
                        }
                    }

                    LabeledContent("回报频率") {
                        Text(String(format: "%.1f Hz", gamepad.snapshot.pollingHz))
                            .monospacedDigit()
                    }
                    LabeledContent("6 轴体感 GCMotion") {
                        Text(gamepad.snapshot.hasMotion ? "支持" : "无")
                            .foregroundStyle(gamepad.snapshot.hasMotion ? .green : .secondary)
                    }
                    LabeledContent("CoreHaptics 马达") {
                        let txt = gamepad.snapshot.supportedHaptics.isEmpty
                            ? "无"
                            : gamepad.snapshot.supportedHaptics.map(\.rawValue).joined(separator: ", ")
                        Text(txt).font(.caption).multilineTextAlignment(.trailing)
                    }
                }

                Section("自动化验收") {
                    Toggle("包含 BLE kr 协议测试", isOn: $coordinator.includeBleKrInAll)
                    Toggle("BLE kr 只读模式，不改写配置", isOn: $coordinator.readOnlyKr)

                    Button {
                        Task { await coordinator.runAll() }
                    } label: {
                        HStack {
                            if coordinator.isRunning {
                                ProgressView().padding(.trailing, 4)
                            }
                            Text(coordinator.isRunning ? "验收执行中..." : "一键运行全套验收")
                                .fontWeight(.semibold)
                        }
                        .frame(maxWidth: .infinity)
                    }
                    .buttonStyle(.borderedProminent)
                    .disabled(coordinator.isRunning)

                    HStack {
                        Button("仅测手柄") {
                            Task { await coordinator.runGamepadOnly() }
                        }
                        .buttonStyle(.bordered)
                        .disabled(coordinator.isRunning)

                        Button("仅测 BLE kr") {
                            Task { await coordinator.runBleKrOnly() }
                        }
                        .buttonStyle(.bordered)
                        .disabled(coordinator.isRunning)

                        Spacer()
                        Button("刷新设备") {
                            gamepad.refreshControllers()
                        }
                        .buttonStyle(.bordered)
                    }
                }

                if !coordinator.latestReport.suites.isEmpty {
                    Section("最新结果汇总") {
                        let r = coordinator.latestReport
                        HStack {
                            Text(r.allPassed ? "OVERALL: PASS" : "OVERALL: FAIL")
                                .font(.headline)
                                .foregroundStyle(r.allPassed ? .green : .red)
                            Spacer()
                            Text("\(r.totalPassed)P / \(r.totalFailed)F / \(r.totalSkipped)S")
                                .font(.subheadline.monospacedDigit())
                        }

                        ForEach(r.suites) { suite in
                            ForEach(suite.checks) { check in
                                CheckRow(check: check)
                            }
                        }
                    }
                }
            }
            .navigationTitle("Chitu Regress")
        }
    }
}

private struct CheckRow: View {
    let check: CheckResult

    private var badgeColor: Color {
        switch check.status {
        case .pass: return .green
        case .fail: return .red
        case .skip: return .orange
        }
    }

    var body: some View {
        VStack(alignment: .leading, spacing: 3) {
            HStack {
                Text(check.status.rawValue)
                    .font(.caption.bold())
                    .padding(.horizontal, 6)
                    .padding(.vertical, 2)
                    .background(badgeColor.opacity(0.18))
                    .foregroundStyle(badgeColor)
                    .clipShape(RoundedRectangle(cornerRadius: 4))
                Text("\(check.id) \(check.title)")
                    .font(.subheadline.weight(.medium))
                Spacer()
                Text("\(check.durationMs)ms")
                    .font(.caption2.monospacedDigit())
                    .foregroundStyle(.secondary)
            }
            Text(check.detail)
                .font(.caption.monospaced())
                .foregroundStyle(.secondary)
        }
        .padding(.vertical, 2)
    }
}

// MARK: - Tab 2: Live Input, Stick Sweep & 6-Axis IMU

private struct LiveInputTab: View {
    @ObservedObject var gamepad: GamepadManager

    private let columns = Array(repeating: GridItem(.flexible(), spacing: 6), count: 6)

    var body: some View {
        NavigationStack {
            ScrollView {
                VStack(spacing: 16) {
                    HStack(spacing: 20) {
                        StickVisualizer(
                            title: "左摇杆",
                            x: gamepad.snapshot.lx,
                            y: gamepad.snapshot.ly,
                            sweep: gamepad.snapshot.leftSweep
                        )
                        StickVisualizer(
                            title: "右摇杆",
                            x: gamepad.snapshot.rx,
                            y: gamepad.snapshot.ry,
                            sweep: gamepad.snapshot.rightSweep
                        )
                    }

                    HStack(spacing: 16) {
                        TriggerBar(title: "ZL / LT", value: gamepad.snapshot.lt)
                        TriggerBar(title: "ZR / RT", value: gamepad.snapshot.rt)
                    }

                    VStack(alignment: .leading, spacing: 8) {
                        HStack {
                            Text("18 键实测矩阵")
                                .font(.headline)
                            Spacer()
                            Text("已测 \(gamepad.snapshot.testedButtons.count)/\(GamepadManager.standardButtonOrder.count)")
                                .font(.caption.monospacedDigit())
                                .foregroundStyle(.secondary)
                        }
                        LazyVGrid(columns: columns, spacing: 6) {
                            ForEach(GamepadManager.standardButtonOrder, id: \.self) { btn in
                                let active = gamepad.snapshot.pressedButtons.contains(btn)
                                let tested = gamepad.snapshot.testedButtons.contains(btn)
                                Text(btn)
                                    .font(.caption.bold())
                                    .frame(maxWidth: .infinity, minHeight: 34)
                                    .background(active ? Color.blue : (tested ? Color.green.opacity(0.22) : Color.secondary.opacity(0.12)))
                                    .foregroundStyle(active ? .white : (tested ? .green : .primary))
                                    .clipShape(RoundedRectangle(cornerRadius: 6))
                            }
                        }
                    }

                    VStack(alignment: .leading, spacing: 6) {
                        HStack {
                            Text("6 轴体感 GCMotion")
                                .font(.headline)
                            Spacer()
                            Text(String(format: "回报 %.1f Hz", gamepad.snapshot.pollingHz))
                                .font(.caption.monospacedDigit())
                                .foregroundStyle(.secondary)
                        }
                        if gamepad.snapshot.hasMotion {
                            let g = gamepad.snapshot.gravity
                            let r = gamepad.snapshot.rotationRate
                            Text(String(format: "重力 G: X=%+.3f  Y=%+.3f  Z=%+.3f  |G|=%.3fg", g.0, g.1, g.2, gamepad.snapshot.gravityMagnitude))
                                .font(.caption.monospaced())
                            Text(String(format: "角速度 rad/s: X=%+.3f  Y=%+.3f  Z=%+.3f", r.0, r.1, r.2))
                                .font(.caption.monospaced())
                        } else {
                            Text("当前模式未暴露 GCMotion，Switch 蓝牙模式下可用。")
                                .font(.caption)
                                .foregroundStyle(.secondary)
                        }
                    }
                    .frame(maxWidth: .infinity, alignment: .leading)
                    .padding()
                    .background(Color.secondary.opacity(0.08))
                    .clipShape(RoundedRectangle(cornerRadius: 10))
                }
                .padding()
            }
            .navigationTitle("输入与体感")
            .toolbar {
                Button("重置记录") {
                    gamepad.resetInteractiveTracking()
                }
            }
        }
    }
}

private struct StickVisualizer: View {
    let title: String
    let x: Float
    let y: Float
    let sweep: StickSweepTracker

    var body: some View {
        VStack(spacing: 6) {
            Text("\(title) \(sweep.completedSectors)/8")
                .font(.subheadline.weight(.medium))
            ZStack {
                Circle()
                    .stroke(sweep.isFullCircle ? Color.green : Color.secondary.opacity(0.35), lineWidth: 2)
                ForEach(0..<8, id: \.self) { idx in
                    let hit = (sweep.sectorsHit & UInt8(1 << idx)) != 0
                    Circle()
                        .fill(hit ? Color.green : Color.secondary.opacity(0.2))
                        .frame(width: 7, height: 7)
                        .offset(
                            x: CGFloat(cos(Double(idx) * Double.pi / 4.0 + Double.pi / 8.0)) * 48,
                            y: CGFloat(-sin(Double(idx) * Double.pi / 4.0 + Double.pi / 8.0)) * 48
                        )
                }
                Circle()
                    .fill(Color.accentColor)
                    .frame(width: 14, height: 14)
                    .offset(x: CGFloat(x) * 44, y: CGFloat(-y) * 44)
            }
            .frame(width: 112, height: 112)
            Text(String(format: "X:%+.2f Y:%+.2f", x, y))
                .font(.caption2.monospaced())
                .foregroundStyle(.secondary)
        }
    }
}

private struct TriggerBar: View {
    let title: String
    let value: Float

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            HStack {
                Text(title).font(.caption.bold())
                Spacer()
                Text(String(format: "%.2f", value)).font(.caption.monospacedDigit())
            }
            ProgressView(value: Double(max(0, min(1, value))))
        }
    }
}

// MARK: - Tab 3: CoreHaptics 4-Motor Tester

private struct HapticsTab: View {
    @ObservedObject var gamepad: GamepadManager
    @State private var intensity: Float = 0.75
    @State private var sharpness: Float = 0.50
    @State private var statusText: String = "点击下方按钮逐个测试握把与扳机马达"

    var body: some View {
        NavigationStack {
            List {
                Section("参数调节") {
                    VStack(alignment: .leading) {
                        Text(String(format: "强度 Intensity: %.0f%%", intensity * 100))
                        Slider(value: $intensity, in: 0.1...1.0)
                    }
                    VStack(alignment: .leading) {
                        Text(String(format: "锐度 Sharpness: %.0f%%", sharpness * 100))
                        Slider(value: $sharpness, in: 0.0...1.0)
                    }
                }

                Section("单马达独立触发") {
                    ForEach(HapticLocalityKind.allCases) { loc in
                        let supported = gamepad.snapshot.supportedHaptics.contains(loc)
                        Button {
                            do {
                                try gamepad.playHapticPulse(locality: loc, intensity: intensity, sharpness: sharpness, durationSeconds: 0.25)
                                statusText = "已触发 \(loc.rawValue) 250ms 脉冲"
                            } catch {
                                statusText = "失败: \(error.localizedDescription)"
                            }
                        } label: {
                            HStack {
                                Text(loc.rawValue)
                                Spacer()
                                Text(supported ? "支持" : "当前模式未暴露")
                                    .font(.caption)
                                    .foregroundStyle(supported ? .green : .secondary)
                            }
                        }
                        .disabled(!supported)
                    }
                }

                Section("组合扫测") {
                    Button("顺序测试全部可用马达") {
                        Task {
                            for loc in gamepad.snapshot.supportedHaptics where loc != .defaultAll {
                                do {
                                    try gamepad.playHapticPulse(locality: loc, intensity: intensity, sharpness: sharpness, durationSeconds: 0.22)
                                    statusText = "正在震动: \(loc.rawValue)"
                                } catch {
                                    statusText = "失败: \(error.localizedDescription)"
                                }
                                try? await Task.sleep(nanoseconds: 320_000_000)
                            }
                            statusText = "顺序扫测完成"
                        }
                    }
                    .disabled(gamepad.snapshot.supportedHaptics.isEmpty)

                    Text(statusText)
                        .font(.caption)
                        .foregroundStyle(.secondary)
                }
            }
            .navigationTitle("CoreHaptics 震动")
        }
    }
}

// MARK: - Tab 4: BLE kr Suite

private struct BleKrTab: View {
    @ObservedObject var coordinator: RegressionCoordinator

    var body: some View {
        NavigationStack {
            List {
                Section("莫派 BLE kr 协议测试") {
                    Toggle("只读模式，跳过 KR5–KR7 写回测试", isOn: $coordinator.readOnlyKr)
                    Button {
                        Task { await coordinator.runBleKrOnly() }
                    } label: {
                        HStack {
                            if coordinator.isRunning {
                                ProgressView().padding(.trailing, 4)
                            }
                            Text(coordinator.isRunning ? "扫描与测试中..." : "运行 BLE kr 验收 KR1–KR8")
                                .fontWeight(.semibold)
                        }
                        .frame(maxWidth: .infinity)
                    }
                    .buttonStyle(.borderedProminent)
                    .disabled(coordinator.isRunning)
                }

                let krSuites = coordinator.latestReport.suites.filter { $0.suite == "kr" }
                if !krSuites.isEmpty {
                    Section("KR 测试结果") {
                        ForEach(krSuites) { s in
                            ForEach(s.checks) { c in
                                CheckRow(check: c)
                            }
                        }
                    }
                }

                Section("实时日志") {
                    if coordinator.logLines.isEmpty {
                        Text("暂无日志").foregroundStyle(.secondary)
                    } else {
                        ForEach(coordinator.logLines.suffix(30), id: \.self) { line in
                            Text(line).font(.caption2.monospaced())
                        }
                    }
                }
            }
            .navigationTitle("BLE kr")
        }
    }
}

// MARK: - Tab 5: Report Preview & AirDrop/Files Export

private struct ExportTab: View {
    @ObservedObject var coordinator: RegressionCoordinator
    @State private var formatIndex = 0

    var body: some View {
        NavigationStack {
            VStack(spacing: 12) {
                Picker("格式", selection: $formatIndex) {
                    Text("Markdown").tag(0)
                    Text("JSON").tag(1)
                }
                .pickerStyle(.segmented)
                .padding(.horizontal)

                HStack(spacing: 12) {
                    if let mdURL = coordinator.exportMarkdownURL {
                        ShareLink(item: mdURL) {
                            Label("导出 Markdown", systemImage: "doc.text")
                                .frame(maxWidth: .infinity)
                        }
                        .buttonStyle(.borderedProminent)
                    }
                    if let jsonURL = coordinator.exportJSONURL {
                        ShareLink(item: jsonURL) {
                            Label("导出 JSON", systemImage: "curlybraces")
                                .frame(maxWidth: .infinity)
                        }
                        .buttonStyle(.bordered)
                    }
                }
                .padding(.horizontal)

                ScrollView {
                    Text(renderedText)
                        .font(.caption.monospaced())
                        .textSelection(.enabled)
                        .frame(maxWidth: .infinity, alignment: .leading)
                        .padding()
                }
                .background(Color.secondary.opacity(0.06))
                .clipShape(RoundedRectangle(cornerRadius: 8))
                .padding(.horizontal)
            }
            .padding(.vertical)
            .navigationTitle("导出验收报告")
            .onAppear {
                coordinator.regenerateExportFiles()
            }
        }
    }

    private var renderedText: String {
        if formatIndex == 0 {
            return coordinator.latestReport.toMarkdown()
        }
        return (try? coordinator.latestReport.toJSONString()) ?? "{}"
    }
}
