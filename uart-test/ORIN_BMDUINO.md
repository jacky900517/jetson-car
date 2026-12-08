# Orin Nano Super ↔ BMduino UART

**最新已通過配置（2026-10-07 19:29，Asia/Taipei）**：新 BM53A367A 使用 **BM-UART-DIAG-1.2**；Orin Pin 8 → 3.3V 供電的 74HC125 → MB D0，MB D1 → Orin Pin 10，共地。實體封包測試 **100/100 通過**，逾時及內容錯誤為 0。複製／燒錄與此配置的測試步驟請看 [D0/D1 韌體說明](BMduino_UART_Test/README.md)。尚未用此新版做移除緩衝器的對照測試。

## 先前 D2/D3（Serial5）測試流程與紀錄

目前進度（2026-10-07 19:04）：使用者確認 Mac 改接 BMduino D2 → USB-UART RXD、開啟接收後 RESET，D13 仍是三閃、兩閃、規律閃，但沒有 RX。尚未確認 Serial5 實體輸出。已另備 [最小 TX 檢查](BMduino_S5_TX_Check/README.md)，用 D13 群組區分初始化拒絕、佇列未排空、TXC 未成立或內部傳送完成；此版本尚待實機編譯燒錄。Orin Pin 8/10 設定沒有變更。

使用 **Orin 40-pin 排針的實體 Pin 8 / Pin 10**，預設 `/dev/ttyTHS1`、115200 baud、8N1、無流量控制。接入 BMduino D0 後 Orin TX 資料消失、移除 D0 分支後恢復，因此目前準備改測 **BM-UART-DIAG-1.3-S5**：BMduino Serial5 的 D3/RX、D2/TX。使用者已確認 D2/D3 空著，D4/D5 有其他模組。需先依 [新版韌體說明](BMduino_UART_Orin_S5/README.md) 複製到 Mac 並編譯燒錄；原 D0/D1 韌體仍保留。

## 接線

停止 UART 程式，移除先前 D0/D1 測試線、Pin 8/10 短接線與 Mac USB-UART 分接線，再使用以下三條線。

| Orin 40-pin 實體腳位 | BM53A367A |
| --- | --- |
| **Pin 8 / TX** | **D3 / RX（Serial5）** |
| **Pin 10 / RX** | **D2 / TX（Serial5）** |
| **Pin 6 / GND** | **GND** |

以上是接頭的實體編號，不是 GPIO 編號。兩台各自供電，共地；不連接 5V、3.3V 電源腳。本流程使用 3.3V UART，不是 RS-232 電壓。請依載板的 Pin 1 標示定位排針。

來源：[NVIDIA Orin Nano 硬體配置與載板規格入口](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/hardware_layout.html)、[NVIDIA 載板規格](https://developer.nvidia.com/downloads/assets/embedded/secure/jetson/orin_nano/docs/jetson_orin_nano_devkit_carrier_board_specification_sp.pdf)。

## Orin 上執行

此 Orin 已有 Python 3 與 pyserial 3.5，帳號也具有 dialout 權限。不要同時執行其他占用 `/dev/ttyTHS1` 的 UART 終端或舊 respond 程式。

```bash
cd /home/jetson/project/uart-test
python3 orin_bmduino.py check
```

預設先讀取板子版本，再傳送 100 次隨機封包並校驗回覆。正常輸出類似：

```text
... BOARD BM-UART-DIAG-1.3-S5
... [ONLINE] #1 pass=1/1 RTT=45.00ms 連續失敗=0
...
... SUMMARY 送出嘗試=100 通過=100 逾時=0 內容錯誤=0 I/O錯誤=0 忽略行數=0
```

這只是格式範例，實際延遲與忽略行數由當次測試決定；開機／狀態文字被忽略是正常的。只收到版本文字不能證明雙向正常；`ONLINE` 表示該次隨機封包成功往返且內容完全一致。

快速試 3 次：

```bash
python3 orin_bmduino.py check --count 3
```

## 持續監看

```bash
python3 orin_bmduino.py monitor
```

每次測試完成後等待 1 秒再測；Ctrl+C 結束並顯示統計。每筆逾時預設上限為 1 秒；開埠後的版本查詢另有最多 1 秒等待。判斷依據是當次完整往返，不是單憑開埠成功或收到舊的 PONG。

| 狀態 | 意義 |
| --- | --- |
| `ONLINE` | 當次 session、seq、payload 與 pong 完全相符 |
| `TIMEOUT` | 在期限內沒有完整有效回覆，不能單憑此結果判定哪條線有問題 |
| `CORRUPT` | 收到此 session/seq 的 pong，但其他內容不一致 |
| `IO_ERROR` | 開埠或讀寫失敗；monitor 模式會關閉後重新開啟同一埠名重試 |
| `ONLINE RECOVERED` | 前次失敗後，本次又成功往返 |

訊號線斷開但裝置節點仍在時，會報 TIMEOUT，之後的封包仍會繼續測試。USB 裝置消失等 I/O 錯誤，monitor 會嘗試重新開啟同一路徑；若 USB 裝置名稱改變，請以新的 `--port` 重新執行。

保存 JSONL 紀錄（每行是一筆測試結果，附加寫入，不覆蓋舊資料）：

```bash
python3 orin_bmduino.py monitor --log orin_bmduino.jsonl
```

紀錄包含時間、狀態、RTT、連續失敗次數、距離上次成功的秒數、版本與 I/O 錯誤。長時間執行的記憶體統計維持固定大小；日誌檔案會持續增長。

## 手動 ping／文字收發

先 Ctrl+C 停止 check 或 monitor，再執行：

```bash
python3 orin_bmduino.py terminal
```

輸入 `/ping` 按 Enter，應收到 `PONG BM53A367A`；輸入 `test123`，應收到 `BMduino RX: test123`。`/status` 顯示韌體版本和板端接收計數。終端按 byte 區塊顯示，完整一行可能分成數個 `[RX]`，不表示損壞。

韌體收到第一個合法自動測試封包後會停止定時狀態文字，LED 繼續閃爍。這是設計行為。手動終端輸入 `/start` 可以恢復每 2 秒的狀態文字，`/stop` 可關閉。

## 參數與限制

- `--port /dev/ttyTHS1`：目前預設。此節點本機指向 `serial@3100000`；此前 Mac ↔ Orin 測試已使用此埠成功。
- `--baud 115200`：兩端必須相同；現有 BMduino 韌體固定 115200。
- `--size 64`：原始隨機資料 bytes，BMduino 支援 1..256，傳輸使用 JSON + hex。
- `--timeout 1`：每次往返秒數；低 baud 或大 payload 時應提高。
- `--interval`：兩次測試之間的等待時間；check 預設 0.05 秒，monitor 預設 1 秒。
- `--count`：check 預設 100、至少 1；monitor 預設 0（持續），也可設定有限次數。
- 結束碼：`0` 有限次數全部通過／正常離開手動終端；`1` 至少一次逾時或內容錯誤；`2` I/O、檔案或參數錯誤；`130` Ctrl+C。有限次數監看即使最後恢復，也保留先前失敗的非零結束碼。

版本資訊來自板端狀態文字，僅供辨識，不是硬體身份驗證。若版本查詢沒有回覆，程式仍會測試協定；完整 ONLINE 表示相容協定的往返成功，BOARD 未知則不聲稱已確認板號。

## 驗證

```bash
python3 -m unittest -v test_orin_bmduino.py
```

測試使用偽終端模擬正常回覆、分段、舊封包、單純 echo、錯誤與恢復。這不取代實體 Orin ↔ BMduino 的接線測試。

首次本機實體埠短測（2026-10-07）：`/dev/ttyTHS1` 可開啟，3 次均逾時，未讀到版本；接線完成狀態當時尚未確認，不能據此判定排針不可用。程式沒有變更 pinmux、系統服務或韌體。

## 排針回送診斷（2026-10-07 後續進度）

BMduino 重啟後，Orin 可正確接收 v1.1 的版本及週期狀態；但 Orin 傳出 `/ping` 後，板端 `rx_bytes` 保持 0。使用者將 BMduino 訊號線分離、短接 Orin 實體 Pin 8 與 Pin 10 後，ASCII 回送仍變成錯誤位元組。

`orin_uart_loopback.py` 對 9600、38400、115200 各測 0x55、0xAA 與隨機 ASCII，共 9 組；這次實體測試 0/9 通過。工具結束會恢復 115200 並釋放序列埠。僅在 **BMduino 訊號線已分離且 Orin Pin 8/10 已短接** 時執行：

```bash
python3 orin_uart_loopback.py
```

需進一步確認腳位設定／實體訊號，尚未確定故障原因。未套用 DMA、pinmux 或開機設定修改。板卡目前為 R36.4.7，UART 節點未帶 dmas/dma-names。

以 root 權限讀取 NVIDIA 指定的 UART1 TX/RX pad 暫存器及相關 kernel 訊息：

```bash
sudo python3 orin_uart_pad_info.py
```

此工具只讀 `/dev/mem` 的兩個 pad 暫存器（TX 0x024300A8、RX 0x024300A0）及 UART kernel 訊息，不寫入寄存器，不改 GPIO、pinmux 或開機設定。需要使用者在 Orin 終端輸入自己的 sudo 密碼，無須提供給聊天。

使用者回報的實際讀值：TX `0x00000400`、RX `0x00000458`；kernel 顯示 `3100000.serial` 的 RX/TX 均使用 PIO。依 [NVIDIA 的 Tegra234 pinctrl 定義](https://github.com/torvalds/linux/blob/master/drivers/pinctrl/tegra/pinctrl-tegra234.c)，TX 為 UARTA、輸出啟用、輸入關閉；RX 為 UARTA、輸入啟用、輸出高阻態並上拉。這些值符合 UART 用法，但不能證明實體訊號品質正常。目前沒有依據改寫 pad 暫存器或套用 DMA 修正。

下一個隔離測試：停止兩端序列埠程式、移除 Orin Pin 8/10 短接，BMduino 訊號線保持分離。將 Orin Pin 8 接到先前已測通的 USB-UART 的 RXD，Pin 6 接 GND；轉接器 USB 接 Mac，TXD 與 VCC 均不接。Mac 以 `uart_test.py terminal` 開啟當前轉接器埠（最近為 `/dev/cu.usbserial-140`），Orin 執行 `python3 orin_bmduino.py terminal`，輸入 `abc123` 並按 Enter。Mac 應收到 `b'abc123\n'`（可能分段顯示）。此測試仍使用 Orin Pin 8 發送，轉接器只是另一個接收端；正確接收只證明該接法下的 TX 可用，並不等於 Orin 與 BMduino 已雙向通過。若有示波器，可比較 Pin 8 空載與接收端接入後的波形，以確認電位與位元時間。

使用者隨後回報：上述 RX-only 接法、115200 baud 下，Mac 的 `/dev/cu.usbserial-140` 完整收到 `[RX] b'abc123\n'`。這次單向文字測試通過，證明 Pin 8 在 CH340 接收端接入時能送出可解碼資料。結合先前 BMduino → Orin 收到正確狀態、Mac ↔ BMduino 100/100 通過，下一步需比較接入 BMduino D0 前後的 Pin 8 訊號。接收端負載、共地與連接條件是待驗證方向，尚不能宣稱已定位根因或直連成功；不因本次成功而忽略先前 0/9 的排針回送失敗。

保留 Mac 的 RXD 觀察分支並接入 BMduino D0、D1 與共地後，使用者回報兩端皆無接收。尚未取得這次的 TX 紀錄或波形，不能直接定為某元件故障。下一步只拔除 BMduino D0 端的分支線，保留 Orin Pin 8 → CH340 RXD、BMduino D1 → Orin Pin 10 及所有 GND；再從 Orin 發送先前成功的 `abc123\n`，確認有 TX 紀錄並觀察 Mac 是否恢復。若恢復，支持 D0 分支接入造成訊號變化；若未恢復，需重新確認已知成功條件，不能將原因直接歸於 D0。

使用者確認移除 D0 分支後「有收到」。此結果支持 D0 分支接入影響 Orin TX；未量測波形，仍不能區分板上 e-Link 電路、上拉或其他分支因素。BMCOM1 本身亦經電位轉換與上拉，不作為這次替代測試。已新增 `BMduino_UART_Orin_S5`，改用使用者確認空著的 D2/D3，並停用 RX 內部上拉。尚待 Mac 目標編譯／燒錄與實體往返驗證；不能把準備好新版等同直連已修復。

使用者已回報 v1.2-S5 在 Mac 非 IAP 設定下編譯／燒錄完成（13964 bytes Flash、7684 bytes RAM），但 D13 完全不亮。原 setup 在首次 LED 更新前執行 UART 初始化及約 270 bytes 的啟動輸出；若底層 TX 未排空，255-byte 可用 TX ring 可能導致 write 等待，這是待驗證假設。已請使用者拔除 USB 與 D2/D3 測試線、使 BMduino 完全斷電後重新供電，先區分上傳後未重新執行與程式啟動異常。

v1.3-S5 已將可見的三次啟動閃燈移到 UART 初始化前，初始化後再閃兩次，並改用有界 TX 佇列及 availableForWrite 流量控制；正常循環持續服務 D13。這是改善啟動觀測及避免 TX ring 滿時阻塞的措施，尚不能由程式修改推定已修復實體板啟動問題。

使用者補充：同一板燒錄基礎 Blink 後，D13 能正常閃爍。此結果確認 LED 與基本程式執行可用，應優先檢查 UART 版本的啟動流程；尚未回報 v1.3-S5 的實體燈號。v1.3-S5 的主機端韌體模擬測試 30/30 通過，Orin checker PTY 測試 9/9 通過；包含 TX 從啟動即無空位時，setup 不呼叫硬體 write，後續 LED/RX 繼續運作。這些不是目標硬體驗證。

使用者隨後確認 v1.3-S5 的 D13「先 3、後 2、然後規律閃爍」：setup、UART 初始化與 RX 上拉設定均已返回，主迴圈持續運作。此燈號不等於 TX 實際排空或 UART 往返成功。準備跑實體短測時，`/dev/ttyTHS1` 被使用者的 `python3 orin_bmduino.py terminal` 占用；已請使用者停止終端並保留 Pin 8 → D3、Pin 10 ← D2、共地的接法後再測。

使用者回覆「已停止」後，確認埠無占用，2026-10-07 18:57（Asia/Taipei）跑 3 次實體 check：通過 0、逾時 3、內容錯誤 0、I/O 錯誤 0、忽略行數 0，未取得版本。未再跑 100 次。紀錄位於 `/tmp/orin-bmduino-s5-check3.jsonl`。

後續原始資料檢查：被動接收 2.5 秒、傳送 `\n/status\n` 後 2.5 秒、傳送 `/ping\n` 後 2.5 秒，三階段均 0 bytes；兩次 write 分別回傳 9、6。紀錄位於 `/tmp/orin-bmduino-s5-raw-probe.json`，埠已關閉。再次核對 HT32 的 USART0 AF6 腳位、時鐘及 IRQ dispatch，未發現可確定的 Serial5 設定錯誤。`begin()` 返回本身不保證成功，燈號不能代替實體資料驗證。

下一步隔離回程：將 BMduino D2 從 Orin Pin 10 拔開，改接已測通的 Mac USB-UART RXD，GND 共地，轉接器 TXD/VCC 不接；Orin Pin 8 → D3 可保留。Mac 開啟接收後重置 BMduino，確認三次＋兩次啟動燈號，以恢復預設週期狀態（先前合法測試封包可能已關閉 heartbeat）。觀察 Mac 是否收到 v1.3-S5 的版本與狀態，再判斷 TX 端或 Orin 接收端。


## 新 MB 的 D0/D1 啟動診斷（2026-10-07）

使用者改用新 BM53A367A、D0/D1 韌體 v1.1，並回報加入 74HC125（3.3V 供電）後仍 TIMEOUT。Orin 端未見序列埠占用；被動接收 5 秒為 0 bytes，隨後傳送 `/start`、`/ping`、`/status` 並分別接收 2.5、1.5、2.5 秒也全為 0 bytes。write 成功只表示主機接受資料，不證明線上送達。工具結束均釋放 `/dev/ttyTHS1`。使用者接著回報 D13 從頭到尾都沒有閃爍；尚未確認此新板的基礎 Blink 是否成功。

原 D0/D1 v1.1 的第一次 LED 更新在 `loop()`，UART 初始化與開機輸出都在其之前，因此「沒有閃燈」無法單獨定位問題。開機輸出本身少於 HT32 core 的 255-byte 可用 TX ring，不能直接斷言它必定因開機佇列滿而卡住。

已將 [D0/D1 韌體](BMduino_UART_Test/README.md) 更新為 **BM-UART-DIAG-1.2**：UART 前閃三次、初始化呼叫返回後閃兩次，運行中持續閃燈；採用有界輸出佇列，避免 TX ring 滿時阻塞 LED/RX 服務。仍使用 Serial D0/RX、D1/TX，不改 RX pull 設定。D0/D1 和既有 S5 的主機端模擬測試共 36/36 通過，Orin checker 可辨識新版狀態；本機無 ARM 目標工具鏈，尚待 Mac 編譯、燒錄及實機驗證。

下一步：先移除新 MB D0/D1 的外接訊號線並保持板子供電，依新版 README 將檔案複製到 Mac 的 `BMduino_UART_v1_2` 資料夾，以 BM53A367A／HT32F52367（非 IAP）編譯並燒錄。燒錄完成後另按 RESET，記錄三次、兩次及運行閃燈是否出現。若連前三次都没有，需在此新板以基礎 Blink 交叉檢查燒錄／供電／啟動；不能把舊板 Blink 成功當成新板已驗證。

使用者依 D0/D1 v1.2 的燒錄步驟回覆燈號為第一種（三次、兩次、持續規律閃爍）。這確認已進入 setup、UART 初始化呼叫返回且主迴圈持續執行；不等同 UART 初始化成功或實體收發通過。準備下一步時發現使用者的 `python3 orin_bmduino.py terminal` 正在占用 `/dev/ttyTHS1`，因此未另開序列埠或中止該程式。已請使用者確認 D0/D1 與 74HC125 的接線恢復；可直接在既有 terminal 觀察版本並傳送 `/ping`，等待實際 RX 輸出。

使用者隨後確認接線恢復，並貼出 `/ping` → `PONG BM53A367A`。自動測試最初因手動 terminal 占用埠而報一次 IO_ERROR；關閉該 terminal 後，2026-10-07 19:28:55 跑 3 次全部通過，19:29:01–19:29:11 跑 100 次全部通過。BOARD 明確辨識為 BM-UART-DIAG-1.2；100 次使用預設 64-byte payload，逾時 0、內容錯誤 0、I/O 錯誤 0、忽略行數 0，RTT min/mean/max 約 42.01/42.21/42.49ms。所有時間為 Asia/Taipei。紀錄：`/tmp/orin-bmduino-d01-v12-check100.jsonl`、`/tmp/orin-bmduino-d01-v12-check100.txt`；check3 的附加紀錄同時保留最初的埠占用事件與後續三筆成功。測試結束埠已釋放。

此結果證明新版韌體搭配現有 74HC125 接法的 D0/D1 短期雙向通訊成功；不把它解讀為已定位舊版不閃燈的唯一原因，也尚未證明緩衝器是否必要。後續可先保持已通過配置。

## Orin USB-UART：CH340 驅動準備（2026-10-07）

使用者改將 USB-UART 插入 Orin，`ports` 只列 ttyTHS1/2。檢查確認 `lsusb` 已有 `1a86:7523` CH340（USB 路徑 1-2.1），但 interface 無 driver；目前 kernel 5.15.148-tegra 的 CONFIG_USB_SERIAL_CH341 未啟用，`modinfo ch341` 找不到模組。此時尚無 ttyUSB 裝置，尚未測試 USB-UART 到 MB 的收發。

已用 NVIDIA jetson_36.4.7 的固定 commit 原始碼，對本機相符 headers 編譯 `drivers/ch341-5.15.148-tegra/ch341.ko`。vermagic、28 個匯入符號 CRC 及與既有 usbserial.ko 共用的 18 個匯入符號 CRC 均通過核對。`sudo -n` 回報需要密碼，尚未載入或永久安裝；已提供使用者在 Orin 終端執行 `sudo modprobe usbserial` 與 `sudo insmod .../ch341.ko`，等待結果。原始碼、重建與卸載方式見 [CH341 驅動說明](drivers/ch341-5.15.148-tegra/README.md)。
