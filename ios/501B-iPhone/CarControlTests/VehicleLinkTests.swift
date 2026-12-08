import XCTest
@testable import CarProtocol

final class VehicleLinkTests: XCTestCase {
    private func connectedLink() -> VehicleLink {
        var link = VehicleLink()
        link.didSendHandshake()
        return link
    }
    private func status(state: UInt8 = 2, reason: UInt8 = 1, flags: UInt8 = 13,
                        direction: UInt8 = 128, output: UInt8 = 0) -> Data {
        Data([0x54, 3, state, reason, flags, direction, output, 65,
              0xFE, 0xFF, 0xFF, 0xFF, 0x78, 0x56, 0x34, 0x12])
    }

    func testFirmwareStatusLayoutAndSignedEncoderCounts() throws {
        let value = try XCTUnwrap(VehicleStatus(status(direction: 127, output: 88)))
        XCTAssertEqual(value.state, .ready)
        XCTAssertEqual(value.direction, -1)
        XCTAssertEqual(value.output, 88)
        XCTAssertEqual(value.angle, 65)
        XCTAssertEqual(value.encoderA, -2)
        XCTAssertEqual(value.encoderB, 0x12345678)
        XCTAssertTrue(value.permitsDrive)
    }

    func testMalformedAndLegacyNotificationsCannotUnlock() {
        XCTAssertNil(VehicleStatus(Data([0x4D, 128, 128])))
        for length in 0..<16 { XCTAssertNil(VehicleStatus(status().prefix(length))) }
        XCTAssertNil(VehicleStatus(status() + Data([0])))
        for (offset, invalid): (Int, UInt8) in [(0, 0x4D), (1, 2), (2, 3), (3, 10), (4, 128), (5, 255), (7, 181)] {
            var bytes = Array(status()); bytes[offset] = invalid
            XCTAssertNil(VehicleStatus(Data(bytes)))
        }
        XCTAssertNil(VehicleStatus(status(state: 0, direction: 129, output: 1)))
        var link = connectedLink()
        XCTAssertFalse(link.receive(Data([0x4D, 128, 128]), at: 0))
        XCTAssertFalse(link.canArm(at: 0))
    }

    func testHardwareAndEmergencyFlagsBlockArming() {
        for flags: UInt8 in [0, 1, 5, 9, 15] {
            var link = connectedLink()
            XCTAssertTrue(link.receive(status(flags: flags), at: 10))
            XCTAssertFalse(link.canArm(at: 10))
        }
        for state: UInt8 in [0, 1] {
            var link = connectedLink()
            link.receive(status(state: state), at: 10)
            XCTAssertFalse(link.canArm(at: 10))
        }
    }

    func testStaleStatusNeverAllowsThrottle() {
        var link = connectedLink()
        var command = DriveCommand(); command.arm(); command.throttle = 1
        XCTAssertEqual(Array(link.packet(for: command, at: 10)), [0x4D, 128, 128])
        link.receive(status(), at: 10)
        XCTAssertTrue(link.canArm(at: 11.5))
        XCTAssertEqual(link.packet(for: command, at: 11), command.packet)
        XCTAssertFalse(link.canArm(at: 11.501))
        XCTAssertEqual(Array(link.packet(for: command, at: 12)), [0x4D, 128, 128])
        XCTAssertFalse(link.canArm(at: 9))
        XCTAssertFalse(link.receive(Data([0]), at: 12))
        XCTAssertFalse(link.canArm(at: 12))
    }

    func testStopHasPriorityAndRetriesUntilObservedLock() {
        var link = connectedLink()
        var command = DriveCommand(); command.arm(); command.throttle = 1
        link.receive(status(), at: 0)
        link.requestStop()
        XCTAssertFalse(link.canArm(at: 0))
        XCTAssertEqual(Array(link.packet(for: command, at: 0)), [0x53, 0, 0])
        // A notification arriving while BLE is still blocked does not confirm a send.
        link.receive(status(state: 0, reason: 3), at: 0.01)
        XCTAssertTrue(link.stopPending)
        link.didSendStop(at: 0.05)
        link.requestStop() // repeated safety requests must not reset the acknowledgement gate
        link.receive(status(), at: 0.1)
        XCTAssertTrue(link.stopPending)
        XCTAssertEqual(link.packet(for: command, at: 0.15), VehicleLink.stopPacket)
        link.receive(status(state: 0, reason: 3), at: 0.2)
        XCTAssertFalse(link.stopPending)
        XCTAssertFalse(link.canArm(at: 0.2))
        XCTAssertEqual(Array(link.packet(for: command, at: 0.2)), [0x4D, 128, 128])
    }

    func testReconnectReadinessDoesNotArmTheAppAutomatically() {
        var link = connectedLink()
        var command = DriveCommand(); command.arm(); command.throttle = 1
        link.receive(status(state: 0, reason: 3), at: 0)
        if !link.canArm(at: 0) { command.stop() }
        link.receive(status(state: 1), at: 0.5)
        link.receive(status(), at: 1)
        XCTAssertTrue(link.canArm(at: 1))
        XCTAssertFalse(command.armed)
        XCTAssertEqual(Array(link.packet(for: command, at: 1)), [0x4D, 128, 128])
    }

    func testNewSessionForgetsReadinessAndPendingStop() {
        var link = VehicleLink(); link.receive(status(), at: 0); link.requestStop()
        link = VehicleLink()
        XCTAssertNil(link.status)
        XCTAssertFalse(link.stopPending)
        XCTAssertFalse(link.canArm(at: 0))
        XCTAssertEqual(Array(VehicleLink.queryPacket), [0x51, 0, 0])
        XCTAssertTrue(link.handshakePending)
        XCTAssertEqual(link.packet(for: DriveCommand(), at: 0), VehicleLink.handshakePacket)
    }

    func testHandshakePrecedesMotionAndStopCancelsPendingHandshake() {
        var link = VehicleLink()
        var drive = DriveCommand(); drive.arm(); drive.throttle = 1
        link.receive(status(), at: 0)
        XCTAssertFalse(link.canArm(at: 0))
        XCTAssertEqual(Array(link.packet(for: drive, at: 0)), [0x48, 0, 0])
        link.didSendHandshake()
        XCTAssertTrue(link.canArm(at: 0))
        link = VehicleLink()
        link.requestStop()
        XCTAssertEqual(link.packet(for: drive, at: 0), VehicleLink.stopPacket)
        link.didSendStop(at: 0)
        link.receive(status(state: 0, reason: 3), at: 0.1)
        XCTAssertFalse(link.handshakePending)
        XCTAssertEqual(Array(link.packet(for: drive, at: 0.1)), [0x4D, 128, 128])
    }

    func testJetsonOwnershipNeverPermitsPhoneThrottle() {
        var link = connectedLink()
        var drive = DriveCommand(); drive.arm(); drive.throttle = 1
        XCTAssertTrue(link.receive(status(flags: 5, direction: 129, output: 40), at: 0))
        XCTAssertFalse(link.canArm(at: 0))
        XCTAssertEqual(Array(link.packet(for: drive, at: 0)), [0x4D, 128, 128])
        XCTAssertTrue(link.status?.explanation.contains("Jetson") == true)
    }
}
