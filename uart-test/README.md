# Mac ↔ Orin UART 測試

若要測試 **Orin ↔ BMduino**，請看 [Orin 與 BMduino 操作說明](ORIN_BMDUINO.md)，在 Orin 執行 `python3 orin_bmduino.py check`。

同一份 Python 3.8+ 程式在 macOS / Jetson Linux 執行。提供文字終端、測試回覆端、隨機封包往返測試。預設 115200 baud、8N1、無硬體／軟體流量控制。

## 接線

Mac 的 USB-UART 轉接器若接 Orin 排針，需交叉 TX/RX 並共地：

| USB-UART | Orin |
| --- | --- |
| TXD | RX |
| RXD | TX |
| GND | GND |

請使用符合載板 UART 邏輯電壓的 USB-TTL 轉接器。Orin Nano 官方開發板擴充排針為 3.3V 訊號；不要接 5V TTL 或 RS-232 電壓。Orin 自行供電，轉接器的 VCC/5V/3V3 電源腳不接。其他 Orin 載板請先核對其手冊及 pinmux。

本機辨識為 Orin Nano Super，存在 `/dev/ttyTHS1` 與 `/dev/ttyTHS2`；存在裝置節點不代表該埠一定對應你所接的排針。下列 `/dev/ttyTHS1` 僅為範例，請按實際接線替換。若兩端各接一個 USB-UART，Orin 端通常會列出 `/dev/ttyUSB*` 或 `/dev/ttyACM*`。

## 安裝（兩台都執行）

將整個 `uart-test` 資料夾複製到 Mac，Orin 上已位於 `/home/jetson/project/uart-test`。兩端進入各自的資料夾：

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python uart_test.py ports
```

Mac 選 USB 轉接器對應的 `/dev/cu.usbserial-*`、`/dev/cu.usbmodem*` 或 `/dev/cu.wchusbserial*`，不要選藍牙埠。可比較插拔前後的清單；若未出現，依轉接器晶片廠商指示確認驅動。

## 自動測試

1. Orin 先啟動回覆端，保持執行：

   ```bash
   python uart_test.py respond --port /dev/ttyTHS1
   ```

2. Mac 開始測試，將範例埠名換成 `ports` 顯示的實際名稱：

   ```bash
   python uart_test.py test --port /dev/cu.usbserial-XXXX --count 100
   ```

Mac 傳出隨機資料，Orin 回覆，Mac 比對整份封包，報告通過／逾時／內容錯誤與 RTT。此測試涵蓋兩個傳輸方向；不代表同時雙向滿載的效能測試。也可交換兩端角色，Mac 跑 `respond`、Orin 跑 `test`。不要同時在兩端只啟動 `test`。

加長測試或更改速率（兩端 baud 必須相同）：

```bash
python uart_test.py test --port /dev/cu.usbserial-XXXX --baud 115200 --count 1000 --size 256 --timeout 2
```

`--size` 是原始隨機 bytes（1–4096），封包用 JSON + hex，線上資料量較大；大封包／低 baud 需提高 `--timeout`。RTT 包含序列化傳輸與作業系統排程。非協定資料、損壞 JSON、舊封包與原樣回送均不算成功；若沒有有效回覆，歸入逾時。有效 pong 的內容不符才計為內容錯誤。忽略行数可以協助辨識雜訊或其他程式輸出。

結束碼：`0` 全部通過或正常離開終端；`1` 測試有失敗；`2` 開埠／I/O／參數錯誤；`130` 使用者中止。Ctrl+C 可結束回覆端。

## 手動雙向文字收發

先關閉自動測試，兩端各啟動終端：

```bash
# Orin
python uart_test.py terminal --port /dev/ttyTHS1
# Mac（另一台電腦）
python uart_test.py terminal --port /dev/cu.usbserial-XXXX
```

任一端輸入文字按 Enter，對端顯示 `[RX]`。預設傳 UTF-8 加 LF，可用 `--newline crlf` 或 `--newline none`；`--hex` 用十六進位顯示接收資料。接收以 bytes 顯示以保留控制字元與非文字內容，中文會顯示 UTF-8 位元組。輸入 `/quit` 或 Ctrl+C 離開。

## 排查

- 完全收不到：檢查 TX/RX 交叉、共地、邏輯電壓、選擇的 UART 與 pinmux。不要只因有 `/dev/ttyTHS*` 就假定排針已配置正確。
- 亂碼／內容不符：兩端 baud 必須一致；縮短導線並確認接地。
- Permission denied：Orin 用 `ls -l /dev/ttyTHS1` 查看群組；若為 `dialout`，可執行 `sudo usermod -aG dialout "$USER"`，完整登出再登入。這會變更帳號群組，程式不會自動執行。
- 埠忙碌／混入登入訊息：檢查 `sudo fuser -v /dev/ttyTHS1` 及 `systemctl status nvgetty.service serial-getty@ttyTHS1.service`。先確認未使用這個 UART 作為管理 console，再處理占用服務。程式不會自動更動系統服務或 pinmux。
- Mac 未找到轉接器：檢查 USB 線、轉接器及晶片廠商驅動。

## 軟體驗證

```bash
python -m unittest -v test_uart.py
```

使用 Linux/macOS 偽終端測試：正常往返、分段讀取、雜訊、內容損壞、逾時、避免原樣 echo 誤判成功，以及回覆端。這些不取代實體 Mac ↔ Orin 接線驗證。

參考：[pySerial API](https://pyserial.readthedocs.io/en/latest/pyserial_api.html)、[NVIDIA Orin Nano 載板規格](https://developer.nvidia.com/downloads/assets/embedded/secure/jetson/orin_nano/docs/jetson_orin_nano_devkit_carrier_board_specification_sp.pdf)。
