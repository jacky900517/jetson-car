import XCTest
@testable import CarProtocol

final class CommandSendScheduleTests: XCTestCase {
    private let neutral = Data([0x4D, 128, 128])

    func testFirstChangedInputDoesNotWaitForHeartbeat() {
        var schedule = CommandSendSchedule()
        XCTAssertTrue(schedule.shouldSend(neutral, at: 0))
        schedule.didSend(neutral, at: 0)
        let moved = Data([0x4D, 150, 160])
        XCTAssertFalse(schedule.shouldSend(moved, at: 0.019))
        XCTAssertTrue(schedule.shouldSend(moved, at: 0.021))
        XCTAssertFalse(schedule.shouldSend(neutral, at: 0.021))
        XCTAssertTrue(schedule.shouldSend(neutral, at: 0.051))
    }

    func testBurstCoalescesToLatestAndReleaseIsNotReplayedAsThrottle() {
        var schedule = CommandSendSchedule()
        schedule.didSend(neutral, at: 0)
        var command = DriveCommand(); command.arm()
        var transmitted = [Data]()
        for (time, value) in [(0.005, 0.3), (0.010, 0.5), (0.015, 0.8), (0.021, 1.0), (0.025, 0.0), (0.042, 0.0)] {
            command.throttle = value
            let packet = command.packet
            if schedule.shouldSend(packet, at: time) {
                transmitted.append(packet)
                schedule.didSend(packet, at: time)
            }
        }
        XCTAssertEqual(transmitted.count, 2)
        XCTAssertEqual(transmitted.last, neutral)
        XCTAssertNotEqual(transmitted.first, neutral)
    }

    func testStopBypassesRateLimitButRetriesArePaced() {
        var schedule = CommandSendSchedule()
        let moved = Data([0x4D, 170, 150])
        schedule.didSend(moved, at: 0)
        XCTAssertTrue(schedule.shouldSend(VehicleLink.stopPacket, at: 0.001))
        schedule.didSend(VehicleLink.stopPacket, at: 0.001)
        XCTAssertFalse(schedule.shouldSend(VehicleLink.stopPacket, at: 0.011))
        XCTAssertTrue(schedule.shouldSend(VehicleLink.stopPacket, at: 0.052))
        var link = VehicleLink(); link.requestStop()
        var command = DriveCommand(); command.arm(); command.throttle = 1
        XCTAssertEqual(link.packet(for: command, at: 0.052), VehicleLink.stopPacket)
    }

    func testBlockedWritesDoNotAdvanceScheduleAndNewSessionResets() {
        var schedule = CommandSendSchedule()
        schedule.didSend(neutral, at: 1)
        let moved = Data([0x4D, 170, 150])
        XCTAssertTrue(schedule.shouldSend(moved, at: 1.1))
        // No didSend when Core Bluetooth refuses a write: the newest neutral
        // remains eligible; no pending movement packet is stored or replayed.
        XCTAssertEqual(schedule.lastPacket, neutral)
        XCTAssertEqual(schedule.lastSentAt, 1)
        XCTAssertTrue(schedule.shouldSend(neutral, at: 1.11))
        schedule = CommandSendSchedule()
        XCTAssertNil(schedule.lastPacket)
        XCTAssertTrue(schedule.shouldSend(neutral, at: 1.111))
    }
}
