// swift-tools-version: 5.9
import PackageDescription
let package = Package(
    name: "CarProtocol",
    products: [.library(name: "CarProtocol", targets: ["CarProtocol"])],
    targets: [
        .target(name: "CarProtocol", path: "CarControl", exclude: ["CarBluetooth.swift", "CarControlApp.swift", "ControlView.swift", "Info.plist", "Assets.xcassets"]),
        .testTarget(name: "CarProtocolTests", dependencies: ["CarProtocol"], path: "CarControlTests")
    ]
)
