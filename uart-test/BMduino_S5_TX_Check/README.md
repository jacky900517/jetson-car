# BMduino Serial5 最小傳送檢查

用於 v1.3-S5「D13 正常、Orin 與 Mac 都收不到 D2」的排查，**不是完整 UART 收發韌體**。原本 `BMduino_UART_Orin_S5` 保留。未確認根因，不能據此宣稱 Serial5 或板子損壞。

板卡為 BM53A367A / HT32F52367（非 IAP），API 已對照 HT32 1.3.0 原始碼。Serial5 使用 USART0、D2/PB0 TX、D3/PB1 RX。測試輸出 `BM-S5-TX-CHECK-1\r\n`，115200 baud / 8N1。

## 複製與燒錄

Mac 先 Ctrl+C 離開序列埠接收，再執行：

```bash
mkdir -p ~/Documents/BMduino_S5_TX_Check
scp jetson@orinnano-super.local:/home/jetson/project/uart-test/BMduino_S5_TX_Check/BMduino_S5_TX_Check.ino ~/Documents/BMduino_S5_TX_Check/
```

在燒錄器選擇以下檔案，編譯並燒錄。不要放進舊草稿資料夾，以免出現重複的 setup/loop。

```text
/Users/Apple/Documents/BMduino_S5_TX_Check/BMduino_S5_TX_Check.ino
```

## 接線與操作

維持目前 Mac 隔離測試接法：BMduino D2 → USB-UART RXD、BMduino GND → USB-UART GND、USB 接 Mac。USB-UART TXD/VCC 不接，D2 不連 Orin Pin 10。Orin Pin 8 → BMduino D3 與共地可以保留。板子自行供電。

```bash
cd ~/Documents
source .venv/bin/activate
python uart_test.py terminal --port /dev/cu.usbserial-140
```

先開啟接收，再按 BMduino RESET。忽略開機快速三閃，等至少三秒，觀察之後**每六秒重複的一組閃燈**。

| 每組次數 | 程式觀察到的狀態 |
| --- | --- |
| 1 | Serial5 初始化狀態為 false；尚不能判定具體衝突來源。 |
| 2 | 兩秒後仍有字元未被接受或留在 core 傳送佇列。 |
| 3 | 字元已提交且 core 佇列空，但 USART 的 TXC 完成旗標未成立。 |
| 4 | 字元已提交、core 佇列空，USART 回報傳送完成。**不代表 Mac 已收到，也不驗證 D2 波形或腳位設定。** |

正常時 Mac 約每六秒收到一次（可能分成數個 RX 區塊）：

```text
[RX] b'BM-S5-TX-CHECK-1\r\n'
```

失敗時鎖定燈號並停止追加資料，直到 RESET。若初始化未返回，開機三閃後可能常亮；若主迴圈未持續執行，就不會有重複群組。本版不處理 `/ping` 或任何 RX。請回報「每組幾閃」和「Mac 是否收到識別文字」。

## 診斷差異與驗證範圍

與 v1.3-S5 相比，本版沒有 JSON 解析、自建 TX 佇列或長狀態字串，並關閉 RXDR/FE 中斷和 USART 接收器，D3 內部上拉維持關閉。這是為了隔離 TX；若成功，仍需逐項排查 RX 活動和原本傳送流程，不能直接歸因於某一環節。

每次 loop 最多交付一個字元，先確認 core 有空位。不呼叫可能無限等待的 flush/end/write_ch；兩秒期限從初始化後起算。只有成功回合才重送下一次識別文字。

`python3 -m unittest -v test_s5_tx_check.py` 的七項主機端故障注入測試已通過，涵蓋四種燈號、卡住時不繼續累積資料、寫入拒絕、成功重送及小緩衝區。這不等於 ARM 目標編譯或電氣驗證。Mac 的目標編譯、燒錄及實機結果仍待確認。
