import XCTest
@testable import CarProtocol

final class DriveCommandTests: XCTestCase {
    func testAnalogTriggerTravelAndSpeedLimit() {
        var command = DriveCommand()
        command.arm()
        var previous = 128
        for step in 0...100 {
            let input = GamepadInput(forward: Double(step) / 100)
            command.throttle = input.throttle
            let encoded = Int(Array(command.packet)[1])
            XCTAssertGreaterThanOrEqual(encoded, previous)
            XCTAssertLessThanOrEqual(encoded, 172)
            previous = encoded
        }
        XCTAssertEqual(GamepadInput(forward: 0.515).throttle, 0.5, accuracy: 0.00001)
        XCTAssertEqual(GamepadInput(forward: 1).throttle, 1)
        XCTAssertEqual(GamepadInput(reverse: 1).throttle, -1)
        XCTAssertEqual(GamepadInput().throttle, 0)
    }

    func testGamepadNeutralInterlockAndDeadzone() {
        XCTAssertTrue(GamepadInput(forward: 0.02, reverse: 0.02, turn: 0.07).isNeutral)
        XCTAssertEqual(GamepadInput(forward: 0.02, reverse: 0.02, turn: 0.07).throttle, 0)
        XCTAssertEqual(GamepadInput(turn: 0.07).steering, 0)
        XCTAssertFalse(GamepadInput(forward: 0.1).isNeutral)
        XCTAssertFalse(GamepadInput(reverse: 0.1).isNeutral)
        XCTAssertFalse(GamepadInput(turn: -0.1).isNeutral)
        XCTAssertFalse(GamepadInput(forward: 1, reverse: 1).isNeutral)
    }

    func testConflictingTriggersAndInvalidSamplesStopThrottle() {
        XCTAssertEqual(GamepadInput(forward: 1, reverse: 0.2).throttle, 0)
        XCTAssertEqual(GamepadInput(forward: 0.2, reverse: 1).throttle, 0)
        let invalid = GamepadInput(forward: .nan, turn: .infinity)
        XCTAssertEqual(invalid.throttle, 0)
        XCTAssertEqual(invalid.steering, 0)
        XCTAssertFalse(invalid.isNeutral)
    }

    func testGamepadSteeringAndUnarmedPacket() {
        XCTAssertEqual(GamepadInput(turn: -1).steering, -1)
        XCTAssertEqual(GamepadInput(turn: 1).steering, 1)
        XCTAssertEqual(GamepadInput(turn: 0.54).steering, 0.5, accuracy: 0.00001)
        var command = DriveCommand()
        command.throttle = GamepadInput(forward: 1).throttle
        XCTAssertEqual(Array(command.packet), [0x4D, 128, 128])
    }

    func testStartsNeutralAndIgnoresUnarmedInput() {
        var command = DriveCommand()
        command.throttle = 1
        command.steering = -1
        XCTAssertEqual(Array(command.packet), [0x4D, 128, 128])
    }

    func testFirmwareEndpointsAndDirection() {
        var command = DriveCommand()
        command.arm()
        command.speedLimit = 1
        command.throttle = 1
        command.steering = -1
        XCTAssertEqual(Array(command.packet), [0x4D, 255, 1])
        command.throttle = -1
        command.steering = 1
        XCTAssertEqual(Array(command.packet), [0x4D, 1, 255])
    }

    func testSpeedLimitLeavesSteeringUnchanged() {
        var command = DriveCommand()
        command.arm()
        command.throttle = 1
        command.steering = 1
        XCTAssertEqual(Array(command.packet), [0x4D, 172, 255])
    }

    func testStopAndRearmNeverRestoreOldInput() {
        var command = DriveCommand()
        command.arm()
        command.throttle = 1
        command.steering = 1
        command.stop()
        XCTAssertFalse(command.armed)
        XCTAssertEqual(Array(command.packet), [0x4D, 128, 128])
        command.arm()
        XCTAssertEqual(Array(command.packet), [0x4D, 128, 128])
    }

    func testOutOfRangeAndNonFiniteInput() {
        var command = DriveCommand()
        command.arm()
        command.speedLimit = 2
        command.throttle = 4
        command.steering = -3
        XCTAssertEqual(Array(command.packet), [0x4D, 255, 1])
        command.throttle = .nan
        command.steering = .infinity
        XCTAssertEqual(Array(command.packet), [0x4D, 128, 128])
    }

    func testAllNormalizedStepsMatchFirmwareNeutralAndAndroidEncoding() {
        var command = DriveCommand()
        command.arm()
        command.speedLimit = 1
        for step in -127...127 {
            command.throttle = Double(step) / 127
            command.steering = Double(-step) / 127
            XCTAssertEqual(Array(command.packet), [0x4D, UInt8(128 + step), UInt8(128 - step)])
        }
    }
}
