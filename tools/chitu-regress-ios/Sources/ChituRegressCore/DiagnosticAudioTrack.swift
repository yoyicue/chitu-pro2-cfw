// SPDX-License-Identifier: GPL-3.0-or-later

#if os(iOS)
import AVFAudio
import Combine
import Foundation

@MainActor
public final class DiagnosticAudioTrack: ObservableObject {
    public enum State: Equatable {
        case idle, playing, interrupted, paused
        case failed(String)
    }

    @Published public var isEnabled: Bool {
        didSet {
            defaults.set(isEnabled, forKey: Self.preferenceKey)
            updatePlayback()
        }
    }
    @Published public private(set) var state: State = .idle
    public var isPlaying: Bool { player?.isPlaying == true }

    private static let preferenceKey = "mcpDiagnosticAudioEnabled"
    private let defaults: UserDefaults
    private let session = AVAudioSession.sharedInstance()
    private var player: AVAudioPlayer?
    private var hasActiveSession = false
    private var serviceRunning = false
    private var controllerConnected = false
    private var subscriptions = Set<AnyCancellable>()

    init(gamepad: GamepadManager, defaults: UserDefaults = .standard) {
        self.defaults = defaults
        defaults.register(defaults: [Self.preferenceKey: true])
        isEnabled = defaults.bool(forKey: Self.preferenceKey)

        gamepad.$snapshot.map(\.connected).removeDuplicates()
            .sink { [weak self] connected in
                guard let self else { return }
                self.controllerConnected = connected
                if self.state == .playing { self.play() }
            }
            .store(in: &subscriptions)

        let center = NotificationCenter.default
        center.publisher(for: AVAudioSession.interruptionNotification, object: session)
            .receive(on: DispatchQueue.main)
            .sink { [weak self] in self?.handleInterruption($0) }
            .store(in: &subscriptions)
        center.publisher(for: AVAudioSession.mediaServicesWereResetNotification, object: session)
            .receive(on: DispatchQueue.main)
            .sink { [weak self] _ in
                guard let self else { return }
                self.player = nil
                self.hasActiveSession = false
                self.state = self.serviceRunning && self.isEnabled ? .paused : .idle
            }
            .store(in: &subscriptions)
    }

    func setServiceRunning(_ running: Bool) {
        guard serviceRunning != running else { return }
        serviceRunning = running
        updatePlayback()
    }

    private func updatePlayback() {
        if serviceRunning && isEnabled {
            play()
        } else {
            stop()
            state = .idle
        }
    }

    private func play() {
        do {
            #if SWIFT_PACKAGE
            let bundle = Bundle.module
            #else
            let bundle = Bundle.main
            #endif
            let name = controllerConnected ? "pulse-connected" : "pulse-disconnected"
            guard let url = bundle.url(forResource: name, withExtension: "wav") else {
                throw CocoaError(.fileNoSuchFile)
            }
            if !hasActiveSession {
                try session.setCategory(.playback, mode: .default, options: [.mixWithOthers])
                try session.setActive(true)
                hasActiveSession = true
            }
            let next = try AVAudioPlayer(contentsOf: url)
            next.numberOfLoops = -1
            next.currentTime = player?.currentTime ?? 0
            player?.stop()
            player = next
            if next.play() {
                state = .playing
            } else {
                stop()
                state = .failed("系统未能启动音频输出")
            }
        } catch {
            stop()
            state = .failed(error.localizedDescription)
        }
    }

    private func stop() {
        player?.stop()
        player = nil
        if hasActiveSession {
            try? session.setActive(false, options: .notifyOthersOnDeactivation)
            hasActiveSession = false
        }
    }

    private func handleInterruption(_ notification: Notification) {
        guard serviceRunning, isEnabled,
              let value = notification.userInfo?[AVAudioSessionInterruptionTypeKey] as? UInt,
              let type = AVAudioSession.InterruptionType(rawValue: value) else { return }
        switch type {
        case .began where state == .playing:
            player?.pause()
            hasActiveSession = false
            state = .interrupted
        case .ended where state == .interrupted:
            let raw = notification.userInfo?[AVAudioSessionInterruptionOptionKey] as? UInt ?? 0
            if AVAudioSession.InterruptionOptions(rawValue: raw).contains(.shouldResume) {
                play()
            } else {
                state = .paused
            }
        default:
            break
        }
    }
}
#endif
