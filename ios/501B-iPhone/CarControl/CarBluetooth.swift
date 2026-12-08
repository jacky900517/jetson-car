import Foundation
import Combine
import CoreBluetooth
import GameController

// Core Bluetooth and all UI/timer callbacks run on the main queue.
final class CarBluetooth: NSObject, ObservableObject, CBCentralManagerDelegate, CBPeripheralDelegate {
    enum Connection: String {
        case idle = "未連線", scanning = "搜尋車子中", connecting = "連線中"
        case discovering = "確認控制服務", ready = "已連線"
    }

    @Published private(set) var connection: Connection = .idle
    @Published private(set) var message = "開啟車子電源，再按連線。"
    @Published var command = DriveCommand()
    @Published private(set) var logs: [String] = []
    @Published private(set) var lastEcho = "—"
    @Published private(set) var signal: Int?
    @Published private(set) var controllerName: String?
    @Published private(set) var gamepadInput = GamepadInput()
    @Published private(set) var usesGamepad = false
    @Published private(set) var vehicle = VehicleLink()
    @Published private(set) var statusFresh = false

    private var controller: GCController?
    private var controllerObservers: [NSObjectProtocol] = []
    private var foreground = true
    private var stopButtonHeld = false

    private var central: CBCentralManager?
    private var peripheral: CBPeripheral?
    private var writer: CBCharacteristic?
    private var receiver: CBCharacteristic?
    private var timeout: DispatchWorkItem?
    private var heartbeat: Timer?
    private var sendSchedule = CommandSendSchedule()
    private var pendingConnection = false
    private var lastTick = ProcessInfo.processInfo.systemUptime
    private var lastWrite = ProcessInfo.processInfo.systemUptime
    private let serviceID = CBUUID(string: "FFF0")
    private let writeID = CBUUID(string: "FFF2")
    private let notifyID = CBUUID(string: "FFF1")

    var isReady: Bool { connection == .ready }
    var isBusy: Bool { connection != .idle || pendingConnection }
    var canArm: Bool {
        foreground && isReady && !command.armed && vehicle.canArm(at: ProcessInfo.processInfo.systemUptime)
    }

    override init() {
        super.init()
        controllerObservers.append(NotificationCenter.default.addObserver(
            forName: .GCControllerDidConnect, object: nil, queue: .main) { [weak self] note in
                guard let pad = note.object as? GCController else { return }
                self?.attachController(pad)
            })
        controllerObservers.append(NotificationCenter.default.addObserver(
            forName: .GCControllerDidDisconnect, object: nil, queue: .main) { [weak self] note in
                guard let self, let pad = note.object as? GCController, self.controller === pad else { return }
                self.stop()
                pad.extendedGamepad?.valueChangedHandler = nil
                self.controller = nil
                self.stopButtonHeld = false
                self.controllerName = nil
                self.gamepadInput = GamepadInput()
                self.message = "手把已斷線，已要求車端停止鎖定；恢復前請中斷並重新連線。"
            })
        findController()
    }

    deinit {
        controllerObservers.forEach(NotificationCenter.default.removeObserver)
    }

    private func findController() {
        if controller == nil, let pad = GCController.controllers().first(where: { $0.extendedGamepad != nil }) {
            attachController(pad)
        }
    }

    private func attachController(_ pad: GCController) {
        guard controller == nil, let gamepad = pad.extendedGamepad else { return }
        stop()
        controller = pad
        controllerName = pad.vendorName ?? "遊戲手把"
        usesGamepad = true
        pad.handlerQueue = .main
        gamepad.valueChangedHandler = { [weak self, weak pad] _, _ in
            guard let self, let pad, self.controller === pad else { return }
            self.readGamepad()
            self.applyGamepadInput()
            self.sendCurrent()
        }
        readGamepad()
        message = "手把已連接。放開 R2／L2、搖桿回正後，按「啟用操作」。"
    }

    private func readGamepad() {
        guard let pad = controller?.extendedGamepad else { return }
        let latest = GamepadInput(forward: Double(pad.rightTrigger.value),
                                  reverse: Double(pad.leftTrigger.value),
                                  turn: Double(pad.leftThumbstick.xAxis.value))
        if gamepadInput != latest { gamepadInput = latest }
        let pressed = pad.buttonB.isPressed
        if usesGamepad && pressed && !stopButtonHeld { stop() }
        stopButtonHeld = pressed
    }

    private func applyGamepadInput() {
        guard usesGamepad, command.armed, foreground, controller != nil else { return }
        if command.throttle != gamepadInput.throttle { command.throttle = gamepadInput.throttle }
        if command.steering != gamepadInput.steering { command.steering = gamepadInput.steering }
    }

    func setTouchInput(_ value: Double, steering: Bool) {
        guard !usesGamepad, command.armed, foreground else { return }
        if steering { command.steering = value } else { command.throttle = value }
        sendCurrent()
    }

    func setGamepadMode(_ enabled: Bool) {
        stop()
        usesGamepad = enabled
    }

    func arm() {
        guard canArm else {
            message = "請先確認車端已就緒、狀態回報正常；鎖定後請中斷並重新連線。"
            return
        }
        if usesGamepad {
            readGamepad()
            guard controller != nil, gamepadInput.isNeutral,
                  controller?.extendedGamepad?.buttonB.isPressed == false else {
                message = "請先連接手把，放開 R2／L2 和 ○，並讓左搖桿回正。"
                return
            }
        }
        guard canArm else { return } // Reading the controller may have requested a stop.
        command.arm()
        message = usesGamepad ? "R2 前進、L2 後退、左搖桿轉向；○ 停止。" : "拖動螢幕搖桿操作；放開回到中立。"
    }

    func enterForeground() {
        foreground = true
        findController()
    }

    func connect() {
        guard !isBusy else { return }
        command.stop()
        vehicle = VehicleLink()
        sendSchedule = CommandSendSchedule()
        statusFresh = false
        pendingConnection = true
        message = "正在確認藍牙權限…"
        if central == nil {
            central = CBCentralManager(delegate: self, queue: .main)
        } else if central?.state == .poweredOn {
            startScan()
        } else {
            handleRadioState()
        }
    }

    private func startScan() {
        guard pendingConnection, central?.state == .poweredOn else { return }
        pendingConnection = false
        connection = .scanning
        message = "搜尋 BMC_CAR，請保持車子在附近。"
        signal = nil
        lastEcho = "—"
        log("開始搜尋 BMC_CAR")
        // Firmware advertises its name and 0x180F, not FFF0. Filtering by FFF0 misses the car.
        central?.scanForPeripherals(withServices: nil, options: [CBCentralManagerScanOptionAllowDuplicatesKey: false])
        setTimeout("找不到 BMC_CAR，請確認電源，並中斷其他裝置與車子的連線。")
    }

    func stop() {
        command.stop()
        if isReady {
            vehicle.requestStop()
            message = "正在要求車端停止鎖定，等待回報。恢復時請中斷並重新連線。"
        }
        sendCurrent()
    }

    func disconnect(reason: String = "已斷線。") {
        stop()
        heartbeat?.invalidate()
        heartbeat = nil
        timeout?.cancel()
        timeout = nil
        pendingConnection = false
        if central?.state == .poweredOn { central?.stopScan() }
        let old = peripheral
        peripheral = nil
        writer = nil
        receiver = nil
        old?.delegate = nil
        if let old, central?.state == .poweredOn { central?.cancelPeripheralConnection(old) }
        connection = .idle
        vehicle = VehicleLink()
        sendSchedule = CommandSendSchedule()
        statusFresh = false
        message = reason
    }

    func leaveForeground() {
        foreground = false
        if isBusy { disconnect(reason: "App 已離開操作畫面，已停止並斷線；回來後請重新連線。") }
        else { command.stop() }
    }

    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        handleRadioState()
    }

    private func handleRadioState() {
        guard let central else { return }
        switch central.state {
        case .poweredOn:
            if pendingConnection { startScan() }
            else if connection == .idle { message = "藍牙已就緒，按連線搜尋車子。" }
        case .unknown, .resetting:
            if connection != .idle { disconnect(reason: "藍牙正在重新啟動，請稍後再連線。") }
            else { message = "正在準備藍牙…" }
        case .poweredOff:
            disconnect(reason: "請先在 iPhone 設定中開啟藍牙，再按連線。")
        case .unauthorized:
            disconnect(reason: "請到「設定 → 隱私權與安全性 → 藍牙」，允許 501B 遙控車使用藍牙。")
        case .unsupported:
            disconnect(reason: "此裝置不支援 BLE。模擬器只能預覽介面，請使用實體 iPhone。")
        @unknown default:
            disconnect(reason: "藍牙目前無法使用。")
        }
    }

    func centralManager(_ central: CBCentralManager, didDiscover device: CBPeripheral,
                        advertisementData: [String: Any], rssi RSSI: NSNumber) {
        guard connection == .scanning else { return }
        let advertisedName = advertisementData[CBAdvertisementDataLocalNameKey] as? String
        guard advertisedName == "BMC_CAR" || device.name == "BMC_CAR" else { return }
        central.stopScan()
        peripheral = device
        device.delegate = self
        signal = RSSI.intValue
        connection = .connecting
        message = "找到 BMC_CAR，正在連線…"
        log("找到車子，訊號 \(RSSI) dBm")
        setTimeout("連線逾時，請重新連線。")
        central.connect(device)
    }

    func centralManager(_ central: CBCentralManager, didConnect device: CBPeripheral) {
        guard peripheral === device, connection == .connecting else { return }
        connection = .discovering
        message = "正在確認車子的控制服務…"
        setTimeout("車子沒有完成服務設定，請確認 BLE 模組韌體後再連線。")
        device.discoverServices([serviceID])
    }

    func centralManager(_ central: CBCentralManager, didFailToConnect device: CBPeripheral, error: Error?) {
        guard peripheral === device else { return }
        fail("連線失敗", error)
    }

    func centralManager(_ central: CBCentralManager, didDisconnectPeripheral device: CBPeripheral, error: Error?) {
        guard peripheral === device else { return }
        fail("車子已斷線，請重新連線", error)
    }

    func peripheral(_ device: CBPeripheral, didDiscoverServices error: Error?) {
        guard peripheral === device, connection == .discovering else { return }
        guard error == nil, let service = device.services?.first(where: { $0.uuid == serviceID }) else {
            fail("找不到 FFF0 控制服務", error); return
        }
        device.discoverCharacteristics([writeID, notifyID], for: service)
    }

    func peripheral(_ device: CBPeripheral, didDiscoverCharacteristicsFor service: CBService, error: Error?) {
        guard peripheral === device, connection == .discovering else { return }
        guard error == nil,
              let tx = service.characteristics?.first(where: { $0.uuid == writeID }),
              let rx = service.characteristics?.first(where: { $0.uuid == notifyID }),
              tx.properties.contains(.writeWithoutResponse), rx.properties.contains(.notify) else {
            fail("車子的 FFF1／FFF2 特徵值不符合控制協定", error); return
        }
        writer = tx
        receiver = rx
        device.setNotifyValue(true, for: rx)
    }

    func peripheral(_ device: CBPeripheral, didUpdateNotificationStateFor characteristic: CBCharacteristic, error: Error?) {
        guard peripheral === device, characteristic === receiver, connection == .discovering else { return }
        guard error == nil, characteristic.isNotifying else { fail("無法啟用車子回傳資料", error); return }
        timeout?.cancel()
        timeout = nil
        command.stop()
        connection = .ready
        message = "連線完成，等待 v2.2.0-DUAL 回報與中立確認，再按「啟用操作」。"
        log("控制服務已就緒")
        lastTick = ProcessInfo.processInfo.systemUptime
        lastWrite = lastTick
        sendCurrent()
        if device.canSendWriteWithoutResponse, let writer {
            device.writeValue(VehicleLink.queryPacket, for: writer, type: .withoutResponse)
        }
        // Input callbacks send immediately when allowed. This timer flushes the
        // latest coalesced value and maintains the heartbeat, without a FIFO.
        let timer = Timer(timeInterval: 0.01, repeats: true) { [weak self] _ in self?.tick() }
        heartbeat = timer
        RunLoop.main.add(timer, forMode: .common)
    }

    func peripheral(_ device: CBPeripheral, didUpdateValueFor characteristic: CBCharacteristic, error: Error?) {
        guard peripheral === device, characteristic === receiver else { return }
        if let error { log("回傳錯誤：\(error.localizedDescription)"); return }
        if let data = characteristic.value {
            lastEcho = data.map { String(format: "%02X", $0) }.joined(separator: " ")
            let wasPending = vehicle.stopPending
            let now = ProcessInfo.processInfo.systemUptime
            if vehicle.receive(data, at: now) {
                statusFresh = true
                if command.armed, vehicle.status?.state == .ready, vehicle.status?.permitsDrive == false {
                    vehicle.requestStop()
                    message = "車端狀態不一致，已要求停止鎖定。"
                }
                if !vehicle.canArm(at: now) { command.stop() }
                if wasPending && !vehicle.stopPending {
                    message = "車端已回報鎖定，動力命令已歸零；恢復前請中斷並重新連線。"
                }
            } else {
                if command.armed { stop() }
                log("無法解析車端回報；需要 v2.2.0-DUAL 韌體（T v3 回報）。")
            }
        }
    }

    private func tick() {
        let now = ProcessInfo.processInfo.systemUptime
        checkTransmissionHealth(at: now)
        lastTick = now
        let fresh = vehicle.isFresh(at: now)
        if statusFresh != fresh { statusFresh = fresh }
        if command.armed && !vehicle.canArm(at: now) { command.stop() }
        if usesGamepad {
            readGamepad()
            if (controller == nil || !foreground) && command.armed { stop() }
            applyGamepadInput()
        }
        sendCurrent()
    }

    private func checkTransmissionHealth(at now: TimeInterval) {
        // Never resume an old throttle after UI scheduling or BLE flow-control stalls.
        if now - lastTick > 0.2 || now - lastWrite > 0.2 {
            command.stop()
            vehicle.requestStop()
            message = "傳送延遲，已要求車端停止鎖定；請確認連線。"
        }
        let fresh = vehicle.isFresh(at: now)
        if statusFresh && !fresh {
            command.stop()
            vehicle.requestStop()
            message = "車端狀態逾時，已要求停止鎖定；尚未確認車端結果。"
        }
    }

    private func sendCurrent() {
        guard isReady, central?.state == .poweredOn, let peripheral, let writer, peripheral.state == .connected,
              peripheral.canSendWriteWithoutResponse else { return }
        let now = ProcessInfo.processInfo.systemUptime
        // Input callbacks can arrive before the timer after a main-thread stall.
        // Check here too, so immediate writes cannot bypass stop protections.
        checkTransmissionHealth(at: now)
        let packet = vehicle.packet(for: command, at: now)
        guard sendSchedule.shouldSend(packet, at: now) else { return }
        peripheral.writeValue(packet, for: writer, type: .withoutResponse)
        sendSchedule.didSend(packet, at: now)
        if packet == VehicleLink.handshakePacket { vehicle.didSendHandshake() }
        if packet == VehicleLink.stopPacket { vehicle.didSendStop(at: now) }
        lastWrite = now
    }

    func peripheralIsReady(toSendWriteWithoutResponse peripheral: CBPeripheral) {
        guard self.peripheral === peripheral else { return }
        // Resume with stop/neutral only. A long BLE stall must never replay throttle.
        let now = ProcessInfo.processInfo.systemUptime
        if now - lastWrite > 0.2 {
            command.stop()
            vehicle.requestStop()
        }
        sendCurrent()
    }

    private func setTimeout(_ text: String) {
        timeout?.cancel()
        let task = DispatchWorkItem { [weak self] in self?.fail(text, nil) }
        timeout = task
        DispatchQueue.main.asyncAfter(deadline: .now() + 15, execute: task)
    }

    private func fail(_ text: String, _ error: Error?) {
        let detail = error.map { "\(text)：\($0.localizedDescription)" } ?? text
        disconnect(reason: detail)
        log(detail)
    }

    private func log(_ text: String) {
        logs.append(text)
        if logs.count > 30 { logs.removeFirst(logs.count - 30) }
    }
}
