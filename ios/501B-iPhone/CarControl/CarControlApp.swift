import SwiftUI

@main
struct CarControlApp: App {
    @StateObject private var bluetooth = CarBluetooth()
    @Environment(\.scenePhase) private var scenePhase

    var body: some Scene {
        WindowGroup {
            ControlView(bluetooth: bluetooth)
                .preferredColorScheme(.dark)
        }
        .onChange(of: scenePhase) { phase in
            if phase != .active { bluetooth.leaveForeground() }
            else { bluetooth.enterForeground() }
        }
    }
}
