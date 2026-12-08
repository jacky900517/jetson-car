# BM53A367A 與 Orin：Serial5 / D2、D3 診斷版

韌體：`BMduino_UART_Orin_S5.ino`，識別碼 **BM-UART-DIAG-1.3-S5**。使用者已確認 BMduino D2、D3 空著。Orin 維持實體 Pin 8 / Pin 10、`/dev/ttyTHS1`，兩端均為 115200 baud、8N1、無流量控制。

這份韌體用 Serial5（USART0 的另一組腳位）避開 D0/D1 與 e-Link32 共用的線路；並在 `begin()` 後關閉 D3 的內部上拉，保留 UART 功能及接收器。原本 `BMduino_UART_Test` 的 D0/D1 版本保留。D4/D5 已有其他模組，不使用。

依據：HT32 1.3.0 的 `variants/BM53A367A/variant.h` 定義 Serial5 TX=PB0/D2、RX=PB1/D3；[官方腳位圖](https://github.com/BestModules-Libraries/BMDuino_Books/blob/main/BM53A367A_full_pinout.png) 可核對 PB0/PB1。`Serial`、`Serial5`、`Serial8` 共用 USART0，本版只初始化 Serial5。不要另外啟用其他 USART0 物件。

## 複製與燒錄

在 Mac 的 shell 執行（若還在 UART terminal，先 Ctrl+C）：

```bash
mkdir -p ~/Documents/BMduino_UART_Orin_S5
scp jetson@orinnano-super.local:/home/jetson/project/uart-test/BMduino_UART_Orin_S5/BMduino_UART_Orin_S5.ino ~/Documents/BMduino_UART_Orin_S5/
```

在「BMduino 燒錄器」選擇：

```text
/Users/Apple/Documents/BMduino_UART_Orin_S5/BMduino_UART_Orin_S5.ino
```

使用 BM53A367A / HT32F52367（非 IAP），執行「編譯並燒錄」並等候成功。新資料夾只放這一份 `.ino`，避免重複 `setup()` / `loop()`。需 HT32 板卡套件（已核對 1.3.0 API），無額外外部函式庫。此測試韌體會取代板上程式；不包含其他模組的應用功能。

## 接線與識別

停止 Orin UART 程式。移除先前 D0/D1 測試線與 Mac USB-UART 分接線；沒有 Pin 8/10 短接線。確認 Orin 已開機、BMduino 有供電，再進行測試。

| Orin 40-pin 實體腳位 | BMduino |
| --- | --- |
| Pin 8 / TX | **D3 / RX** |
| Pin 10 / RX | **D2 / TX** |
| Pin 6 / GND | GND |

兩板各自供電，只接以上訊號與共地，不連接 VCC / 5V / 3.3V。D2/D3 不能接其他模組。本接法不經 BMCOM1；不需要調整 BMCOM1 電壓跳線。

v1.3-S5 的 D13 燈號分階段：

1. **先閃三次**（亮／滅各 150ms）：已進入 setup，尚未呼叫 UART。
2. 暗 500ms 後進行 UART 初始化，此期間 D13 亮著；**再閃兩次**表示初始化與 RX 上拉設定已返回。
3. 再暗 500ms 後開始**每 500ms 亮／滅**的運行燈號，並分批送出開機資訊。

若只看到三次後常亮，表示可能停在 UART 初始化階段；若連前三次都沒看到，需查重啟、供電、燒錄位置或 setup 之前的啟動。燈號是執行階段證據，不等於 UART 實體往返成功。預設每兩秒從 D2 輸出版本與接收計數，應以 `BM-UART-DIAG-1.3-S5` 確認新版。

傳送增加固定 1024-byte 佇列，每次 loop 最多交付 16 bytes，且僅在 core TX ring 有空位時交付；TX ring 滿時繼續處理 LED/RX，不在傳送函式等待空位。輸入過快或 TX 長時間不排空會耗盡佇列，狀態的 `tx_overflows` 記錄寫入遭拒次數；此時不能宣稱封包可靠送達。此措施不能排除初始化卡住、硬體 fault 或中斷風暴。

## Orin 測試

```bash
cd /home/jetson/project/uart-test
python3 orin_bmduino.py terminal
```

應收到包含以下識別的狀態行（可能分多個 `[RX]` 顯示）：

```text
BM-UART-DIAG-1.3-S5 Serial5 D3/RX D2/TX rx_pull=none uptime_ms=...
```

輸入 `/ping` 後按 Enter，應收到 `PONG BM53A367A`。`/status` 顯示 `rx_bytes`、`lines`、`pong`；`/start`、`/stop` 控制定時訊息。一般文字會加上 `BMduino RX: ` 回覆。

停止 terminal 後先跑三次：

```bash
python3 orin_bmduino.py check --count 3
```

三次通過後再跑完整測試：

```bash
python3 orin_bmduino.py check --count 100
```

收到合法自動測試封包後會停止定時狀態，LED 持續閃爍；可用 `/start` 恢復狀態。沿用 `uart-test-v1`，payload 大小支援 1..256 bytes。Orin 程式已更新以辨識完整的 `1.2-S5` / `1.3-S5` 版本，使用指令不變；Mac 的 `uart_test.py` 不需修改。

D3 已關閉內部上拉；測試時應接著正常供電且有驅動的 Orin TX，勿將懸空時的接收雜訊當作有效通訊。若仍失敗，記錄新版狀態和 `rx_bytes`，不能只因換脚位或 LED 閃爍就宣稱直連通過。

## 驗證範圍

本機使用 `python3 -m unittest -v test_bmduino.py` 進行主機端 C++ 模擬測試，並核對 HT32 1.3.0 的 Serial5 腳位、GPIO API 與初始化順序。本機無 ARM 工具鏈。使用者已在 Mac 的 BMduino 燒錄器成功編譯並寫入 v1.2-S5（Flash 13964 bytes、RAM 7684 bytes），但回報 D13 完全不亮；啟動與電氣相容性仍待確認。正在確認完全斷電再上電後的行為；上傳紀錄未顯示重啟動作，但不能據此斷言 MCU 處於 halt 狀態。

使用者回報 v1.2-S5 燒錄成功但 D13 完全不亮後，已在 v1.3-S5 增加上述開機階段燈號與分批 TX。v1.3-S5 尚待 Mac 目標編譯、燒錄及實機驗證。
