import Foundation

/// v3 dual-source firmware notification: T, version, state, reason, flags, direction, speed,
/// servo angle, encoder A (LE int32), encoder B (LE int32).
struct VehicleStatus: Equatable {
    enum State: UInt8 { case locked = 0, waitingNeutral = 1, ready = 2 }
    let state: State
    let reason: UInt8
    let flags: UInt8
    let direction: Int
    let output: Int
    let angle: Int
    let encoderA: Int32
    let encoderB: Int32

    init?(_ data: Data) {
        let b = Array(data)
        guard b.count == 16, b[0] == 0x54, b[1] == 3,
              let state = State(rawValue: b[2]), [0, 1, 3, 4, 5, 6, 7, 8].contains(b[3]), b[4] & 0xC0 == 0,
              (127...129).contains(b[5]), b[7] <= 180 || b[7] == 255 else { return nil }
        // A locked/waiting vehicle must not report residual commanded drive.
        guard state == .ready || (b[5] == 128 && b[6] == 0) else { return nil }
        self.state = state
        reason = b[3]; flags = b[4]; direction = Int(b[5]) - 128
        output = Int(b[6]); angle = Int(b[7])
        func count(_ offset: Int) -> Int32 {
            var value: UInt32 = 0
            for i in 0..<4 { value |= UInt32(b[offset + i]) << (i * 8) }
            return Int32(bitPattern: value)
        }
        encoderA = count(8); encoderB = count(12)
    }

    var permitsDrive: Bool { state == .ready && reason == 1 && flags & 0x0F == 0x0D }
    var title: String {
        switch state {
        case .locked: return "車端已鎖定"
        case .waitingNeutral: return "車端確認中立中"
        case .ready: return permitsDrive ? "車端已就緒" : "其他來源控制中"
        }
    }
    var explanation: String {
        if state == .waitingNeutral { return "保持油門與方向中立約 300 ms，等待工作燈亮起。" }
        if permitsDrive { return "車子已就緒；按下方「啟用操作」才會接受手機油門。" }
        if state == .ready && flags & 8 == 0 {
            return "車輛目前由 Jetson UART 控制；先在 Jetson 中斷 UART，再重新連接手機。"
        }
        switch reason {
        case 3: return "停止鎖定已生效；中斷並重新連線，保持中立，再按「啟用操作」。"
        case 4: return "車端曾斷線；請重新連線，等待中立確認。"
        case 5: return "車端指令逾時；請重新連線並保持中立。"
        case 6: return "控制來源已變更；請確認 Jetson 已中斷 UART，再重新連接手機。"
        case 7: return "車端執行延遲，已鎖定；確認車子後重新連線。"
        case 8: return "車端硬體故障；檢查模組與接線並重新上電。重新連線無法解除此故障。"
        default: return "保持 App 未啟用，重新連線並等待中立確認；不需要操作車上開關。"
        }
    }
}

/// Session state and stop retransmission policy, independent of Core Bluetooth.
struct VehicleLink {
    static let handshakePacket = Data([0x48, 0, 0])
    static let stopPacket = Data([0x53, 0, 0])
    static let queryPacket = Data([0x51, 0, 0])
    private(set) var status: VehicleStatus?
    private(set) var receivedAt: TimeInterval?
    private(set) var stopPending = false
    private(set) var handshakePending = true
    private var stopSentAt: TimeInterval?

    func isFresh(at now: TimeInterval) -> Bool {
        guard let receivedAt else { return false }
        return now >= receivedAt && now - receivedAt <= 1.5
    }
    func canArm(at now: TimeInterval) -> Bool {
        !handshakePending && !stopPending && isFresh(at: now) && status?.permitsDrive == true
    }
    mutating func didSendHandshake() { handshakePending = false }
    mutating func requestStop() {
        handshakePending = false // Never follow a stop with an automatic handshake.
        if !stopPending { stopSentAt = nil }
        stopPending = true
    }
    mutating func didSendStop(at now: TimeInterval) {
        if stopPending && stopSentAt == nil { stopSentAt = now }
    }
    @discardableResult
    mutating func receive(_ data: Data, at now: TimeInterval) -> Bool {
        guard let next = VehicleStatus(data) else { return false }
        status = next; receivedAt = now
        if stopPending, let sentAt = stopSentAt, now >= sentAt,
           next.state == .locked, next.output == 0, next.direction == 0 {
            stopPending = false; stopSentAt = nil
        }
        return true
    }
    func packet(for command: DriveCommand, at now: TimeInterval) -> Data {
        if stopPending { return Self.stopPacket }
        if handshakePending { return Self.handshakePacket }
        return canArm(at: now) ? command.packet : Data([0x4D, 128, 128])
    }
}

/// Trigger travel, not adaptive trigger resistance. Both triggers pressed means zero throttle.
struct GamepadInput: Equatable {
    var forward: Double = 0
    var reverse: Double = 0
    var turn: Double = 0

    private var valid: Bool { forward.isFinite && reverse.isFinite && turn.isFinite }
    var isNeutral: Bool { valid && forward <= 0.03 && reverse <= 0.03 && abs(turn) <= 0.08 }
    var throttle: Double {
        guard valid else { return 0 }
        let r2 = Self.axis(forward, deadzone: 0.03)
        let l2 = Self.axis(reverse, deadzone: 0.03)
        return r2 > 0 && l2 > 0 ? 0 : r2 - l2
    }
    var steering: Double { valid ? Self.axis(turn, deadzone: 0.08) : 0 }

    private static func axis(_ value: Double, deadzone: Double) -> Double {
        let magnitude = min(1, max(0, (abs(value) - deadzone) / (1 - deadzone)))
        return value < 0 ? -magnitude : magnitude
    }
}

/// Keep only the latest command. Changed inputs may send every 20 ms; unchanged
/// commands need only a 50 ms heartbeat. A new stop bypasses the movement limit.
struct CommandSendSchedule {
    private(set) var lastPacket: Data?
    private(set) var lastSentAt: TimeInterval?

    func shouldSend(_ packet: Data, at now: TimeInterval) -> Bool {
        guard let lastSentAt, let lastPacket else { return true }
        if packet == VehicleLink.stopPacket && lastPacket != packet { return true }
        let elapsed = now - lastSentAt
        return elapsed >= 0.05 || (packet != lastPacket && elapsed >= 0.02)
    }

    mutating func didSend(_ packet: Data, at now: TimeInterval) {
        lastPacket = packet
        lastSentAt = now
    }
}

/// Wire format shared with firmware/car_control: ['M', throttle, steering].
struct DriveCommand {
    var throttle: Double = 0
    var steering: Double = 0
    var speedLimit: Double = 0.35
    private(set) var armed = false

    mutating func arm() {
        throttle = 0
        steering = 0
        armed = true
    }

    mutating func stop() {
        throttle = 0
        steering = 0
        armed = false
    }

    var packet: Data {
        guard armed else { return Data([0x4D, 128, 128]) }
        return Data([0x4D, Self.byte(throttle * Self.clamp(speedLimit, 0, 1)), Self.byte(steering)])
    }

    private static func clamp(_ value: Double, _ lower: Double, _ upper: Double) -> Double {
        value.isFinite ? min(upper, max(lower, value)) : 0
    }

    private static func byte(_ value: Double) -> UInt8 {
        // Matches Android Math.round for the nonnegative encoded value.
        UInt8((128 + clamp(value, -1, 1) * 127).rounded(.toNearestOrAwayFromZero))
    }
}
