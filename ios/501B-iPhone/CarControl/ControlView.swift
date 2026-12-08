import SwiftUI

struct ControlView: View {
    @ObservedObject var bluetooth: CarBluetooth
    private let accent = Color(red: 0.43, green: 0.91, blue: 0.69)

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 22) {
                HStack {
                    VStack(alignment: .leading, spacing: 4) {
                        Text("501B").font(.system(size: 36, weight: .black, design: .rounded))
                        Text("藍牙遙控車").font(.subheadline).foregroundStyle(.secondary)
                    }
                    Spacer()
                    Image(systemName: "car.side.fill").font(.system(size: 32)).foregroundStyle(accent)
                }
                VStack(alignment: .leading, spacing: 12) {
                    HStack {
                        Circle().fill(bluetooth.isReady ? accent : .orange).frame(width: 8, height: 8)
                        Text(bluetooth.connection.rawValue).font(.headline)
                        Spacer()
                        Text("BMC_CAR").font(.caption.monospaced()).foregroundStyle(.secondary)
                    }
                    Text(bluetooth.message).font(.subheadline).foregroundStyle(.secondary).fixedSize(horizontal: false, vertical: true)
                    Button {
                        if bluetooth.isBusy { bluetooth.disconnect() } else { bluetooth.connect() }
                    } label: {
                        Label(bluetooth.isBusy ? "中斷連線" : "連線到車子", systemImage: bluetooth.isBusy ? "xmark.circle" : "antenna.radiowaves.left.and.right")
                            .frame(maxWidth: .infinity).padding(.vertical, 5)
                    }
                    .buttonStyle(.borderedProminent).tint(accent).foregroundStyle(.black)
                }
                .padding(18).background(Color.white.opacity(0.06), in: RoundedRectangle(cornerRadius: 20))

                vehiclePanel

                HStack {
                    Text("操作控制").font(.title3.bold())
                    Spacer()
                    Text(bluetooth.command.armed ? "App 已啟用" : "App 未啟用")
                        .font(.caption.bold()).foregroundStyle(bluetooth.command.armed ? accent : .secondary)
                }
                Picker("操作方式", selection: Binding(get: { bluetooth.usesGamepad }, set: { bluetooth.setGamepadMode($0) })) {
                    Text("螢幕搖桿").tag(false)
                    Text("PS5／遊戲手把").tag(true)
                }
                .pickerStyle(.segmented)
                .disabled(bluetooth.command.armed)
                if bluetooth.usesGamepad {
                    gamepadPanel
                } else {
                HStack(alignment: .center, spacing: 16) {
                    AxisPad(title: "油門", vertical: true, value: Binding(
                        get: { bluetooth.command.throttle },
                        set: { bluetooth.setTouchInput($0, steering: false) }),
                            enabled: bluetooth.isReady && bluetooth.command.armed, accent: accent)
                    AxisPad(title: "轉向", vertical: false, value: Binding(
                        get: { bluetooth.command.steering },
                        set: { bluetooth.setTouchInput($0, steering: true) }),
                            enabled: bluetooth.isReady && bluetooth.command.armed, accent: accent)
                }
                Text("按住並拖動搖桿；放開即回到中立。")
                    .font(.footnote).foregroundStyle(.secondary).frame(maxWidth: .infinity)
                }

                VStack(spacing: 8) {
                    HStack {
                        Text("最高油門").font(.subheadline)
                        Spacer()
                        Text("\(Int(bluetooth.command.speedLimit * 100))%")
                            .monospacedDigit().foregroundStyle(accent)
                    }
                    Slider(value: $bluetooth.command.speedLimit, in: 0.1...1, step: 0.05)
                        .tint(accent).accessibilityLabel("最高油門")
                        .disabled(bluetooth.command.armed)
                }
                Text("離開 App 或鎖定螢幕會停止並斷線。車上 A1／D10 開關不參與韌體控制；請用 App 的停止鎖定。")
                    .font(.footnote).foregroundStyle(.secondary)

                DisclosureGroup("連線資訊") {
                    VStack(alignment: .leading, spacing: 8) {
                        Text("回傳：\(bluetooth.lastEcho)")
                        if let signal = bluetooth.signal { Text("搜尋時訊號：\(signal) dBm") }
                        ForEach(Array(bluetooth.logs.enumerated()), id: \.offset) { _, line in Text(line) }
                    }
                    .font(.caption.monospaced()).frame(maxWidth: .infinity, alignment: .leading).padding(.top, 10)
                }
                .font(.subheadline).tint(accent)
            }
            .padding(22).frame(maxWidth: 560)
            .frame(maxWidth: .infinity)
        }
        .background(Color(red: 0.04, green: 0.07, blue: 0.09))
        .safeAreaInset(edge: .bottom) { controlBar }
    }

    private var controlBar: some View {
        HStack(spacing: 12) {
            Button { bluetooth.arm() } label: {
                Label("啟用操作", systemImage: "play.fill")
                    .frame(maxWidth: .infinity).padding(.vertical, 12)
            }
            .buttonStyle(.bordered).tint(accent).disabled(!bluetooth.canArm)
            Button { bluetooth.stop() } label: {
                Label("停止鎖定", systemImage: "stop.fill")
                    .font(.headline).frame(maxWidth: .infinity).padding(.vertical, 12)
            }
            .buttonStyle(.borderedProminent).tint(.red)
        }
        .padding(.horizontal, 22).padding(.vertical, 10)
        .background(Color(red: 0.04, green: 0.07, blue: 0.09))
    }

    private var vehiclePanel: some View {
        VStack(alignment: .leading, spacing: 10) {
            if bluetooth.vehicle.stopPending {
                Label("正在要求停止鎖定", systemImage: "hourglass")
                    .font(.headline).foregroundStyle(.orange)
                Text("等待車端回報；尚未確認停止結果。")
                    .font(.footnote).foregroundStyle(.secondary)
            }
            if bluetooth.isReady && bluetooth.statusFresh, let status = bluetooth.vehicle.status {
                Label(status.title, systemImage: status.permitsDrive ? "checkmark.circle.fill" : "lock.fill")
                    .font(.headline).foregroundStyle(status.permitsDrive ? accent : .orange)
                Text(status.explanation).font(.footnote).foregroundStyle(.secondary)
                Text("車端動力命令：\(status.direction * status.output * 100 / 255)%（非實測車速）")
                    .font(.subheadline).monospacedDigit()
                DisclosureGroup("車端詳細狀態") {
                    VStack(alignment: .leading, spacing: 4) {
                        Text(status.angle == 255 ? "舵機：尚未設定" : "舵機設定：\(status.angle)°")
                        Text("編碼器 A：\(status.encoderA)　B：\(status.encoderB)")
                        Text("狀態碼：\(status.state.rawValue)／原因：\(status.reason)")
                    }.font(.caption.monospaced())
                }.font(.footnote)
            } else {
                Label(bluetooth.isReady ? "等待有效車端狀態" : "車端狀態尚未連線", systemImage: "antenna.radiowaves.left.and.right")
                    .font(.headline).foregroundStyle(.orange)
                Text(bluetooth.isReady ? "需要 v2.2.0-DUAL 韌體持續回報；尚未收到或已逾時時無法啟用。" : "連接車子 → 保持中立 → 車端就緒 → 啟用操作。停止後中斷並重新連線。")
                    .font(.footnote).foregroundStyle(.secondary)
            }
        }
        .padding(18).frame(maxWidth: .infinity, alignment: .leading)
        .background(Color.white.opacity(0.06), in: RoundedRectangle(cornerRadius: 20))
    }

    private var gamepadPanel: some View {
        VStack(alignment: .leading, spacing: 14) {
            Label(bluetooth.controllerName ?? "尚未連接手把", systemImage: "gamecontroller.fill")
                .font(.headline).foregroundStyle(bluetooth.controllerName == nil ? Color.orange : accent)
            if bluetooth.controllerName == nil {
                Text("按住手把 PS＋Create 至燈條閃爍，再到 iPhone「設定 → 藍牙」配對。")
                    .font(.footnote).foregroundStyle(.secondary)
            }
            triggerMeter("R2 前進", value: bluetooth.gamepadInput.forward)
            triggerMeter("L2 後退", value: bluetooth.gamepadInput.reverse)
            HStack {
                Text("左搖桿轉向")
                Spacer()
                Text("\(Int(bluetooth.gamepadInput.steering * 100))%")
                    .monospacedDigit()
            }.font(.subheadline)
            Text("手機油門命令：\(Int(bluetooth.command.throttle * bluetooth.command.speedLimit * 100))%")
                .font(.headline).foregroundStyle(accent)
            Text("扳機按越深，油門越大；放開油門歸零。\n同時按 R2＋L2 時油門歸零；○ 要求停止鎖定。\n啟用前請放開扳機並讓左搖桿回正。")
                .font(.footnote).foregroundStyle(.secondary)
        }
        .padding(18).background(Color.white.opacity(0.06), in: RoundedRectangle(cornerRadius: 20))
    }

    private func triggerMeter(_ title: String, value: Double) -> some View {
        VStack(spacing: 5) {
            HStack {
                Text(title)
                Spacer()
                Text("\(Int(value * 100))%").monospacedDigit()
            }.font(.subheadline)
            ProgressView(value: min(1, max(0, value))).tint(accent)
        }
    }
}

private struct AxisPad: View {
    @GestureState private var dragging = false
    let title: String
    let vertical: Bool
    @Binding var value: Double
    let enabled: Bool
    let accent: Color

    var body: some View {
        VStack(spacing: 12) {
            Text(title).font(.headline)
            GeometryReader { geometry in
                let dimension = vertical ? geometry.size.height : geometry.size.width
                let travel = max(1, (dimension - 58) / 2)
                ZStack {
                    RoundedRectangle(cornerRadius: 24).fill(Color.white.opacity(0.05))
                    RoundedRectangle(cornerRadius: 4)
                        .fill(Color.white.opacity(0.12))
                        .frame(width: vertical ? 4 : max(4, geometry.size.width - 40), height: vertical ? geometry.size.height - 40 : 4)
                    VStack {
                        if vertical { Text("前進").padding(.top, 9) }
                        Spacer()
                        if vertical { Text("後退").padding(.bottom, 9) }
                    }.font(.caption2).foregroundStyle(.secondary)
                    if !vertical {
                        HStack { Text("左"); Spacer(); Text("右") }
                            .font(.caption2).foregroundStyle(.secondary).padding(.horizontal, 10).offset(y: 43)
                    }
                    Circle()
                        .fill(enabled ? accent : Color.gray)
                        .frame(width: 52, height: 52)
                        .overlay(Image(systemName: vertical ? "arrow.up.arrow.down" : "arrow.left.arrow.right")
                            .font(.title3.bold()).foregroundStyle(.black))
                        .offset(x: vertical ? 0 : value * travel, y: vertical ? -value * travel : 0)
                }
                .contentShape(Rectangle())
                .gesture(DragGesture(minimumDistance: 0)
                    .updating($dragging) { _, active, _ in active = true }
                    .onChanged { gesture in
                        guard enabled else { return }
                        let displacement = vertical ? -gesture.translation.height : gesture.translation.width
                        value = min(1, max(-1, displacement / travel))
                    }
                    .onEnded { _ in value = 0 })
            }
            .frame(height: 190)
            .opacity(enabled ? 1 : 0.5)
            .accessibilityLabel("\(title)搖桿")
            .accessibilityValue("\(Int(value * 100))%")
        }
        .frame(maxWidth: .infinity)
        .onChange(of: enabled) { active in if !active { value = 0 } }
        .onChange(of: dragging) { active in if !active { value = 0 } }
        .onDisappear { value = 0 }
    }
}
