# BM53A367A D0/D1 UART 測試（Mac／Orin）

Arduino sketch：`BMduino_UART_Test.ino`。使用硬體 **Serial**、115200 baud、8N1，無流量控制。不要把 `.ino` 改成 `.nio`。

目前韌體識別碼：**BM-UART-DIAG-1.2**。

## 新增的燒錄後檢查

- **D13／LED_BUILTIN**：進入 `setup()` 先閃 3 次（亮／滅各 150ms），此時尚未呼叫 UART；暗 500ms 後亮燈並呼叫 `Serial.begin()`，返回後再閃 2 次；再暗 500ms 後進入每 500ms 亮／滅的運行燈號。看 D13 指示燈，不是 PWR 電源燈。開機階段使用短暫 `delay()`，運行燈號不使用 `delay()`。
- **版本識別**：啟動 READY 與每次定時狀態都包含 `BM-UART-DIAG-1.2`，可與先前的診斷程式區分。LED 表示程式進度，不能取代燒錄器的寫入／校驗成功訊息，也不能證明 UART 實體通訊成功。
- **預設每 2 秒主動回報**：即使 Mac 晚開啟終端，也能看到狀態；不需先傳 `/start`。

v1.1 的第一次閃燈在 `loop()`，位於 UART 初始化與開機輸出之後，無法用「完全不閃」區分未啟動與 UART 階段異常。v1.2 將三次閃燈移至 UART 之前，並採用固定 1024-byte 傳送佇列；每次 `loop()` 最多傳送 16 bytes，且只在 core TX ring 有空位時呼叫硬體 `write()`。這避免 TX ring 滿時阻塞 LED/RX 服務，但不能排除初始化卡住、硬體 fault 或中斷風暴，尚未證明使用者的實體故障原因。

先拔除 D0/D1 的外接訊號線，保持板子供電，燒錄後按 RESET 觀察：

| 燈號 | 下一步判斷 |
| --- | --- |
| 三次都沒有出現 | 尚未確認 `setup()` 執行；查燒錄目標、RESET、供電，並在這片新板燒基礎 Blink 交叉檢查 |
| 三次後，暗一下再常亮，沒有後兩次 | 可能停在 UART 初始化或其啟用的中斷階段 |
| 三次、兩次、持續規律閃 | UART 初始化呼叫已返回且主迴圈持續運作；再接回訊號線做 UART 測試 |

初始化返回不代表 UART 初始化一定成功；運行燈號也不保證 TX 實際送出。若要確認開機燈號，請在燒錄完成後另按一次 RESET，避免錯過上傳結束前的閃燈。

例如尚未收到任何資料時：

```text
BM-UART-DIAG-1.2 Serial D0/RX D1/TX uptime_ms=4500 rx_bytes=0 lines=0 pong=0 auto=0 last_rx=-- tx_overflows=0
```

| 欄位 | 意義 |
| --- | --- |
| `rx_bytes` | 韌體從 UART 讀到的累積位元組數，包含錯誤資料與行尾 |
| `lines` | 非空且未因超長／NUL 丟棄的完整輸入行數 |
| `pong` | `/ping` 指令的回覆次數 |
| `auto` | 自動測試封包的回覆次數 |
| `last_rx` | 最後一個接收位元組的十六進位，LF 為 `0A`、CR 為 `0D`；未接收時 `--` |
| `tx_overflows` | 軟體傳送佇列滿而拒絕寫入的次數；非零表示可能遺失輸出，不能宣稱傳送可靠 |

全新啟動後只輸入一次 `/ping`（預設 LF），預期收到 PONG，接著狀態為 `rx_bytes=6 lines=1 pong=1`。若狀態持續更新但 `rx_bytes` 不增加，表示韌體未從 D0 收到資料；若增加但沒有正常回覆，則可查收到的內容、行尾或完整行解析。

定時狀態只在沒有待處理輸入、沒有未完成輸入行，且接收閒置至少 20ms 時輸出。未完成的行閒置 2 秒後會回報錯誤並恢復狀態輸出。`/stop` 只停止定時狀態，LED 持續閃爍；`/start` 可恢復。

## 接線

| Mac 的 USB-UART 轉接器 | BM53A367A |
| --- | --- |
| TXD | **D0 / RX** |
| RXD | **D1 / TX** |
| GND | **GND** |
| VCC / 5V / 3V3 | **不接** |

採用 3.3V UART 邏輯電位的 USB-TTL 轉接器，板子由自身獨立電源供電。注意供電電壓選擇和 UART 訊號電位是不同事項；勿使用 RS-232 電位。D0/D1 不要同時連接其他 UART 裝置；測試時關閉 Arduino 序列監控視窗，保持板子獨立供電。

依照 [Best Modules BM53A367A 官方腳位圖](https://github.com/BestModules-Libraries/BMDuino_Books/blob/main/BM53A367A_full_pinout.png)，本版使用 D0/RX、D1/TX 對應的 Serial；不使用 D20/D21 的 Serial1。請依板上的 D0/D1 標示接線。

## 燒錄

先在 Mac 按 Ctrl+C 關閉 UART 終端，將更新的單一 `.ino` 複製到版本專用資料夾，避免舊 `test.ino` 一起編譯：

```bash
mkdir -p ~/Documents/BMduino_UART_v1_2/BMduino_UART_Test
scp jetson@orinnano-super.local:/home/jetson/project/uart-test/BMduino_UART_Test/BMduino_UART_Test.ino ~/Documents/BMduino_UART_v1_2/BMduino_UART_Test/
```

1. 在「BMduino 燒錄器」選取 `~/Documents/BMduino_UART_v1_2/BMduino_UART_Test/BMduino_UART_Test.ino`，使用 BM53A367A／HT32F52367（非 IAP）設定，按「編譯並燒錄」。也可使用已安裝對應板卡套件的 Arduino IDE。
2. 等待燒錄器明確顯示完成；只複製檔案或只編譯不會更新板上的程式。
3. 草稿目錄不能混入另一個也定義 `setup()`／`loop()` 的 `.ino`；不要把診斷版 `test.ino` 放進來。
4. **燒錄埠和測試用 USB-UART 埠是不同用途**；Mac 測試時選 USB-UART 的 `/dev/cu.usbserial-140`（若插拔後改名，以 ports 清單為準）。
5. 上傳完成後保持板子供電，按 RESET 檢查上述 D13 階段燈號；確認主迴圈持續運作後再接回 UART 訊號線。終端收到 `BM-UART-DIAG-1.2` 可確認新版韌體。

## 手動測試

Mac 使用既有程式與虛擬環境：

```bash
cd /Users/Apple/Documents
source .venv/bin/activate
python uart_test.py terminal --port /dev/cu.usbserial-140
```

輸入 `test123` 按 Enter，預期收到 `BMduino RX: test123`。

| 輸入後按 Enter | 功能 |
| --- | --- |
| `/ping` | 回覆 `PONG BM53A367A` |
| `/status` | 立即顯示版本、UART、接收計數及開機毫秒數 |
| `/start` | 恢復每 2 秒主動回報狀態 |
| `/stop` | 關閉定時傳送 |
| 其他一般文字 | 回覆 `BMduino RX: 原文字` |

Mac 終端的 `/quit` 是本機離開指令，不會送到板子。韌體以 LF 或 CRLF 判定行尾，請保留終端預設 LF，不使用 `--newline none`。

## 自動測試

先關閉手動終端，避免兩個程式同時開同一埠：

```bash
python uart_test.py test --port /dev/cu.usbserial-140 --count 100
```

韌體收到合法測試封包會自動關閉定時訊息，LED 繼續閃爍；把 `ping` 改為 `pong` 並保留 session、seq、payload，交由 Mac 校驗。正常應全部 PASS。不需要執行 Python respond，回覆端就是板子韌體。測試後可在 terminal 輸入 `/start` 恢復定時訊息。

本版為小記憶體韌體，支援 `--size 1..256`（Mac 預設 64）；例如 `--count 1000 --size 256`。只解析現有 Python 工具輸出的固定格式 compact JSON，並非通用 JSON 伺服器。文字最多 767 bytes（CRLF 的 CR 也占空間）；超長或含 NUL 的行會丟棄至下一個 LF。未結束的行閒置 2 秒會清除並回報錯誤。

驗證指令（在 uart-test 目錄）：`python3 -m unittest -v test_bmduino.py`。

主機驗證：D0/D1 與 S5 韌體共 36 項模擬 Arduino API 的 C++ 測試通過，包含 UART 前的開機燈號、初始化順序、TX 從啟動即無空位與後續壅塞時的 LED/RX 服務、佇列耗盡與恢復，以及原本的文字／封包協定。本機無 ARM 目標工具鏈。

## Orin USB-UART 測試

維持目前的 **BM-UART-DIAG-1.2** 韌體，USB-TTL 轉接器插在 **Orin 的 USB**，使用 **3.3V UART 訊號電位**。這次直接接 USB-TTL，不經 74HC125：

| Orin 上的 USB-UART 轉接器 | BM53A367A |
| --- | --- |
| TXD | **D0 / RX** |
| RXD | **D1 / TX** |
| GND | **GND** |
| VCC / 5V / 3V3 | **不接** |

MB 保持獨立供電。先移除原本 **74HC125 第 3 腳輸出 → MB D0** 及 **MB D1 → Orin Pin 10** 的訊號線，避免 D0/D1 同時連到其他 UART。轉接器的供電跳線不一定會改變 TXD 訊號電位，請確認訊號本身為 3.3V。

在 Orin 查詢插入後的序列埠：

```bash
cd /home/jetson/project/uart-test
python3 uart_test.py ports
```

以下以 `/dev/ttyUSB0` 為例；實際也可能是 `/dev/ttyACM0` 或其他編號，請依清單替換。這些是埠名範例，不代表已偵測到 USB-UART。

```bash
python3 orin_bmduino.py terminal --port /dev/ttyUSB0
```

輸入 `/ping` 按 Enter，預期收到 `PONG BM53A367A`。按 **Ctrl+C** 關閉終端、釋放序列埠後，先做 3 次往返檢查：

```bash
python3 orin_bmduino.py check --port /dev/ttyUSB0 --count 3
```

3/3 通過後再測 100 次：

```bash
python3 orin_bmduino.py check --port /dev/ttyUSB0 --count 100
```

預期通過 100、逾時 0、內容錯誤 0、I/O 錯誤 0。上述是 USB-UART 的測試步驟，尚無這組接法的實測通過紀錄。

## Orin 實體驗證（2026-10-07）

使用者依 v1.2 燒錄步驟回報 D13 三次、兩次、持續規律閃爍，並在手動終端送出 `/ping` 收到 `PONG BM53A367A`。已確認接線如下，兩端使用 115200 baud、8N1：

| 接線 | 實際配置 |
| --- | --- |
| Orin TX → MB RX | Orin 實體 Pin 8 → 74HC125 第 2 腳（A），第 3 腳（Y）→ MB D0 |
| MB TX → Orin RX | MB D1 → Orin 實體 Pin 10 |
| 緩衝器 | 74HC125 供電 3.3V，第一通道 /OE 第 1 腳接 GND；Orin、MB、緩衝器共地 |

此配置的 [74HC125 接線圖](../assets/74hc125-orin-bmduino-v1.png) 已保存。圖中 Orin 使用 J12 實體腳位編號；DIP 圖為頂視圖、缺口朝上。黑色圓點表示相接，無圓點的交叉不相接。此圖對應 Orin 排針加 74HC125 的配置，USB-UART 直連測試請依上一節接線。

Orin 實測識別為 `BM-UART-DIAG-1.2`，先 3/3 通過，再 100/100 通過；100 次測試為預設 64-byte 隨機 payload，逾時、內容錯誤與 I/O 錯誤皆為 0，平均 RTT 約 42.21ms。這確認上述配置的一次短期往返測試成功，尚不能推定不加 74HC125 也能通，或定位 v1.1 失敗的唯一原因。

停止手動終端後，在 Orin 執行：

```bash
cd /home/jetson/project/uart-test
python3 orin_bmduino.py check --count 100
```

本次完整紀錄：`/tmp/orin-bmduino-d01-v12-check100.jsonl` 與 `/tmp/orin-bmduino-d01-v12-check100.txt`。測試後序列埠已釋放；合法自動封包會關閉定時訊息，可在 terminal 輸入 `/start` 或重置板子恢復。
