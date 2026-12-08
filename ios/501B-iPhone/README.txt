501B 遙控車 — iPhone 1.3.0（build 5）
更新日期：2026-10-20

配套韌體：v2.2.0-DUAL（BLE T v3 狀態）。舊版 T v2 會被拒絕，不能混用。
原始碼已納入 Mac /Users/Apple/MyCode/jetson-car/ios/501B-iPhone，並依專案規則同步到 Orin；iOS 的編譯、簽署與安裝在 Mac 進行。

使用流程
1. 先在 Jetson 網頁中斷 UART，開啟「501B 遙控車」，按「連線到車子」。
2. App 完成 BLE 服務設定後自動送一次 H 握手，再送中立。無須操作車上 A1 或 D10。
3. 中立確認 300 ms、車端就緒後，按「啟用操作」。預設最高油門為 35%。
4. 螢幕搖桿操作油門與轉向；或使用手把 R2 前進、L2 後退、左搖桿轉向、○ 停止鎖定。
5. 停止或逾時後，按「中斷連線」再按「連線到車子」，待就緒後重新按「啟用操作」。
6. 切換到 Jetson 自走前，先中斷手機 BLE，再於 Jetson 網頁連接 UART。

行為
- A1 啟動與 D10 急停完全不參與韌體控制。實體急停不能透過這份韌體停車，請用 App 的停止鎖定。
- BLE 與 UART 只有一個來源可以控制。Jetson 擁有控制權時，手機不能啟用油門，畫面顯示其他來源控制中。
- 放開搖桿／扳機送中立並逐步減少輸出；停止鎖定送 S，要求立即取消驅動。零輸出不是實測停止或機械煞車。
- 離開 App／鎖定螢幕會停止並斷線。手把失聯、操作來源更換、傳送延遲、狀態失效皆停用操作。
- 停止確認前持續重送 S；停止會取消尚未送出的握手。重新連線或車端就緒不會自動恢復油門。
- 沿用觸控、PS5／遊戲手把、最高油門限制、最新值優先傳送與約 50 ms 心跳；無背景持續駕駛。

協定
名稱 BMC_CAR，FFF0 服務、FFF1 通知、FFF2 Write Without Response。
H：48 00 00；M：4D 油門 轉向（中立 80 80）；S：53 00 00；Q：51 00 00。
T：16 bytes，第二 byte 為 3；其餘欄位為狀態、原因、旗標、方向、輸出、舵角與兩組 int32 小端序編碼器。
BLE 每次連線只接受一次 H。停止後不能以重複 H 或持續中立解鎖，必須重新連線。

開發
App 只使用 SwiftUI、Core Bluetooth、Game Controller，沒有第三方 App 依賴。
在專案根目錄執行：
swift test --package-path ios/501B-iPhone --scratch-path .orin-sync/ios-swift-tests

Xcode 專案：ios/501B-iPhone/CarControl.xcodeproj，scheme CarControl。
沿用既有 Bundle Identifier 與簽署 Team，更新安裝保留原 App 身分。Personal Team 描述檔有期限，到期須重新簽署，單純重裝舊 IPA 不會展延。
Mac 的 Xcode 偵錯映像目前不支援這台 iPhone；編譯簽署後可沿用已安裝的 pymobiledevice3，透過已信任 USB 安裝服務安裝，不需要更動手機信任或安全設定。

驗證限制
協定／韌體模擬與目標板編譯不等於實車測試。此次不燒錄板子或驅動馬達；使用新版 App 前需要上傳 v2.2.0-DUAL 韌體。

2026-10-20 驗證紀錄
23 項 Swift 協定測試通過；iOS 裝置版編譯、簽署驗證通過。
已透過 USB 更新連接的 iPhone，讀回 App 版本確認為 1.3.0（5）。
本次簽署描述檔到期時間：2026-11-04 15:01:40（Asia/Taipei）；到期前需重新簽署並安裝。
2026-10-28 重新簽署：Xcode devicectl 仍無法掛載此 iPhone 的開發者映像，改用 pymobiledevice3 USB 安裝，讀回 1.3.0（5）。

來源：Wai-0424/501b-ai-car-ble-control，原始參考 8d0c70fd18b8b8692f62be4021d76986aac7c462。保留原 LICENSE；本次未發布 GitHub 遠端。
