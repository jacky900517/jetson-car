# AI 自走車與 UART 通訊協定整合說明

> 本文件整合《AI自走車.pdf》與《車2_UART通訊協定與Checksum說明.pdf》。原始紀錄、程式碼摘錄與整理時的校核註記分開呈現；本文件未進行車輛實測或硬體驗證。
>
> 兩份來源分別描述車體量測與車 2 通訊實作，未明確確認為同一台車。因此，以下保留各自資料脈絡，不直接認定車體量測值就是車 2 的規格。


## 2. 車體規格與量測紀錄

來源：《AI自走車.pdf》第 3 至 7 頁。

| 項目 | 原始資料 | 備註 |
| --- | --- | --- |
| 車長 | 約 39 cm | 車體外觀量測 |
| 車寬 | 22 cm | 車體外觀量測 |
| 車高 | 約 19 cm | 車體外觀量測 |
| 軸距 | 28 cm | 原簡報標示值 |
| 迴轉半徑 | 約 160 cm | 原文為「輪胎打死大約 160 cm」 |
| 車重 | 約 2.2 kg | 未加裝 Jetson Orin Nano |
| 最大油門測試距離 | 200 cm | 原簡報所載測試條件 |
| 最大油門通過時間 | 2.34 秒 | 原簡報所載量測值 |


### 2.2 車體量測原圖

下列圖像保留原 PDF 頁面，供核對照片及標示。

![車體長寬高量測，來源：AI自走車.pdf 第 3 頁](assets/vehicle-dimensions.png)

![軸距量測，來源：AI自走車.pdf 第 4 頁](assets/vehicle-wheelbase.png)

![迴轉半徑量測，來源：AI自走車.pdf 第 5 頁](assets/vehicle-turning-radius.png)

![車重紀錄，來源：AI自走車.pdf 第 6 頁](assets/vehicle-weight.png)

## 3. 電路與電器接線

來源：《AI自走車.pdf》第 8 頁。

![電路電器接線圖](assets/vehicle-wiring.png)

### 3.1 原圖所示元件

| 元件／標示 | 原圖所示用途或連接 |
| --- | --- |
| 牧田電源 | 供應系統電力；原圖未標示輸入電壓 |
| XL4015 | 輸出標示 12 V，連接 XY-160D |
| LM2596 | 輸出標示 5 V，供應圖中相關周邊 |
| BMduino BM53A367A | 控制板，圖示包含 D8、D3、D4 與序列通訊接腳 |
| 藍牙模組 BMC77M001 | 具有 5 V、GND、TX、RX 接腳 |
| XY-160D | 馬達驅動模組，圖示具有 PWM、INT1、INT2 與馬達輸出 |
| PCA9685 | 圖中使用 CH0、CH1、CH2 連接伺服與馬達控制線 |
| 7414 | 位於 BMduino D8 與 XY-160D PWM 的訊號路徑上 |
| MOTOR | 馬達端包含 MOTOR+、MOTOR-、5 V、GND、ChannelA、ChannelB |
| 伺服馬達 | 具有 5 V、GND、PWM 接腳 |

### 3.2 主要連接關係

依原圖可辨識的連線整理如下：

- 電源分別接至 XL4015、LM2596 與 BMduino 的電源輸入。
- XL4015 的 12 V 輸出接至 XY-160D 的電源輸入，XY-160D 再連接馬達的 MOTOR+ 與 MOTOR-。
- LM2596 的 5 V 輸出供應藍牙模組、PCA9685、伺服馬達及馬達端的 5 V 接腳。
- 藍牙模組的 TX 與 RX 與 BMduino 的 RX 與 TX 交叉連接。
- BMduino D8 經圖中標示的 7414 連接至 XY-160D 的 PWM。
- PCA9685 CH1 連接 XY-160D INT2，CH2 連接 INT1，CH0 連接伺服馬達 PWM。
- 馬達端的 ChannelA、ChannelB 分別連接至 BMduino D3、D4。

**整理註記：**本節僅轉錄原圖可辨識的內容。原圖未完整呈現 Jetson Orin 的 UART 接線，也未標出 PCA9685 與控制板間的 I²C 連接；不能單憑此圖補定其實際接腳或接線方式。

## 4. 車 2 UART 通訊概要

來源：《車2_UART通訊協定與Checksum說明.pdf》第 1 頁。

| 項目 | 設定 |
| --- | --- |
| 通訊兩端 | Jetson Orin 與 BMduino |
| 通訊介面 | UART |
| Baud rate | 460800 baud |
| 傳輸格式 | 8N1：8 個資料位元、無同位元檢查、1 個停止位元 |
| 資料編碼 | ASCII 純文字 |
| 命令方向 | Orin → BMduino，封包種類為 `CMD` |
| 狀態方向 | BMduino → Orin，封包種類為 `STA` |
| 封包校驗 | 單一 byte 的 XOR Checksum，以兩位大寫十六進位表示 |

封包未加密。Checksum 用於偵測資料錯誤，不用於隱藏內容。

## 5. 封包格式與符號

來源：通訊協定文件第 1 頁，表一。

原文件範例：

```text
<CMD,seq 1,fwa 0,bwl -60,bwr 60,cs 6F>
```

實際傳輸在 `>` 後加上換行字元 `\n`。以下用跳脫表示法呈現行尾；傳輸時是換行控制字元，不是字面上的反斜線與字母 n：

```text
<CMD,seq 1,fwa 0,bwl -60,bwr 60,cs 6F>\n
```

| 符號／片段 | 定義 |
| --- | --- |
| `<` | 封包起始記號 |
| `>` | 封包結束記號 |
| `\n` | 封包末端的換行控制字元，供接收端逐行讀取 |
| `,` | 欄位分隔符號 |
| `key value` | 欄位採「鍵、單一空白、值」表示 |
| 第一欄位 | 固定為封包種類 `CMD` 或 `STA` |
| 末欄位 | 固定為 `cs`，值為兩位大寫十六進位校驗碼 |

## 6. CMD 命令封包

來源：通訊協定文件第 2 頁，表二。

### 6.1 欄位定義

| 欄位 | 意義 | 協定範圍 | 正負號意義 | 型別 |
| --- | --- | --- | --- | --- |
| `seq` | 封包序號，每次傳送遞增 1 | 0～65535，溢位歸零 | 無正負號 | `uint16` |
| `fwa` | 前輪轉向角度 | -90～90 | 0：直行；負值：左轉；正值：右轉 | `int` |
| `bwl` | 左輪速度 | -100～100 | 0：停止；正值：前進；負值：後退 | `int` |
| `bwr` | 右輪速度 | -100～100 | 同 `bwl` | `int` |
| `cs` | Checksum | `00`～`FF` | 無正負號 | `uint8` |

**整理註記：**來源未定義 `bwl`、`bwr` 的物理速度單位或與實際車速的換算關係，不宜直接視為 cm/s、m/s 或其他物理速度。

### 6.2 協定範圍與實際安全限制

| 項目 | 協定規格 | Orin 端預設限制 | BMduino 韌體限制 |
| --- | --- | --- | --- |
| `fwa` | ±90° | ±50° | ±60° |
| `bwl`、`bwr` | ±100 | ±100 | ±100 |

Orin 端的 `uart_bridge_node.py` 在送出 CMD 前先行限制數值：

- `max_steer_deg` 預設為 `50.0`。
- `max_wheel_speed` 預設為 `100.0`。

BMduino 接收 CMD 後再次限制：

- `steerAngle` 限制為 -60～60。
- `leftSpeed` 與 `rightSpeed` 限制為 -100～100。

原文件說明，車 2 轉向機構在 ±60° 內的實測運作正常，未出現卡死。依文件所載預設設定，正常經由 Orin 節點送出的命令，實際以較嚴格的 ±50° 為上限；韌體的 ±60° 是另一層防護。這些設定不可直接推定適用於其他車輛。

## 7. STA 狀態封包

來源：通訊協定文件第 3 頁，表三。

| 欄位 | 意義 | 範圍與單位 | 正負號意義 | 型別 |
| --- | --- | --- | --- | --- |
| `ackseq` | BMduino 最後一次通過 Checksum 驗證的 CMD `seq` | 0～65535 | 無正負號 | `uint16` |
| `S1` | 感測器 1 回讀值，例如 TOF 測距 | 現階段固定為 -1；日後接上感測器後預計回傳 mm | -1：無效值；其餘依原文件描述為正距離值 | `int` |
| `cs` | Checksum | `00`～`FF` | 無正負號 | `uint8` |

`S1 = -1` 表示尚未接上感測器，不能解讀為實際距離。`ackseq` 的文件定義是接收與校驗狀態，不等同於車輛已完成對應動作。

## 8. Checksum 計算與驗證

來源：通訊協定文件第 3 頁。

### 8.1 計算規則

1. 取 `<` 與 `>` 之間的內容。
2. 排除末尾的 `,cs XX` 欄位。
3. 將保留文字逐字元轉為 ASCII 數值。
4. 從 `0` 開始，對每個 byte 執行 XOR（互斥或）。
5. 將結果表示為兩位大寫十六進位字串。

校驗範圍包含有效內容中的逗號、空白與負號；不包含 `<`、`>`、`,cs XX` 或行尾換行字元。

### 8.2 範例

欲計算的有效內容：

```text
CMD,seq 1,fwa 0,bwl -60,bwr 60
```

逐 byte XOR 的結果為 `0x6F`，因此完整封包為：

```text
<CMD,seq 1,fwa 0,bwl -60,bwr 60,cs 6F>\n
```

**整理校核：**已依此字串重新計算，結果與原文件的 `6F` 一致。

### 8.3 接收端處理

- 校驗值相符：依接收程式繼續處理封包。
- 校驗值不相符：捨棄整筆封包。
- BMduino 的範例在驗證失敗時增加 `cmdChecksumFailCount`，不執行該筆命令，亦不更新 `lastCmdMs`。

### 8.4 原文件的實測紀錄

| 項目 | 紀錄 |
| --- | --- |
| 測試日期 | 2026 年 9 月 11 日 |
| 封包類型 | STA |
| 樣本數 | 約 5150 筆 |
| Checksum 驗證失敗 | 3 筆 |
| 失敗比例 | 約 0.06% |

**整理校核：**`3 ÷ 5150 × 100% ≈ 0.0583%`，與原文件的約 0.06% 一致。原文件據此認為兩端演算法一致並能偵測偶發錯誤；但僅憑失敗筆數無法確認錯誤原因一定是雜訊，也無法證明所有傳輸錯誤都會被 XOR Checksum 偵測。

## 9. BMduino 韌體端程式碼（C++）

來源：通訊協定文件第 4 頁。以下為原文件程式碼摘錄；維持原本邏輯，統一排版。這些片段不是可獨立編譯的完整韌體。

### 9.1 計算 Checksum

```cpp
// 計算 checksum：將 s[0..len-1] 逐字元進行 XOR 運算
uint8_t xorChecksum(const char* s, size_t len) {
  uint8_t cs = 0;
  for (size_t i = 0; i < len; i++) cs ^= (uint8_t)s[i];
  return cs;
}
```

### 9.2 接收 CMD 並驗證 Checksum

```cpp
// 接收 CMD 時進行 checksum 驗證，驗證失敗則捨棄整筆封包，
// 不執行動作、亦不更新 lastCmdMs
bool verifyAndStripChecksum(char* frame) {
  char* csPos = strstr(frame, ",cs ");
  if (csPos == nullptr) return false;
  size_t payloadLen = (size_t)(csPos - frame);
  uint8_t expected = (uint8_t)strtoul(csPos + 4, nullptr, 16);
  if (xorChecksum(frame, payloadLen) != expected) return false;
  frame[payloadLen] = '\0';
  return true;
}

void handleFrame(char* frame) {
  if (!verifyAndStripChecksum(frame)) {
    cmdChecksumFailCount++;
    return;
  }
  // 解析 seq/fwa/bwl/bwr 各欄位，seq 值存入 lastRxSeq，供回傳 ackseq 之用
}
```

**整理註記：**依校驗範圍及此函式邏輯，傳入 `frame` 前須已移除封包外層的 `<`、`>` 與行尾字元。原文件未提供該前置處理的完整程式。

### 9.3 回傳 STA

```cpp
// 回傳 STA 時，組成字串、計算 checksum 並附加於封包末端
void sendStatus() {
  char payload[48];
  snprintf(payload, sizeof(payload), "STA,ackseq %d,S1 -1", lastRxSeq);
  uint8_t cs = xorChecksum(payload, strlen(payload));
  char line[64];
  snprintf(line, sizeof(line), "<%s,cs %02X>\n", payload, cs);
  startSend(bmSender, line);
}
```

### 9.4 套用欄位與範圍限制

```cpp
void applyCommand(const char* key, int value) {
  if (strcmp(key, "seq") == 0) {
    lastRxSeq = value;
  } else if (strcmp(key, "fwa") == 0) {
    steerAngle = constrain(value, -60, 60);   // 車2 機構安全上限
  } else if (strcmp(key, "bwl") == 0) {
    leftSpeed = constrain(value, -100, 100);
  } else if (strcmp(key, "bwr") == 0) {
    rightSpeed = constrain(value, -100, 100);
  }
}
```

## 10. Orin 端程式碼（Python／ROS 2）

來源：通訊協定文件第 5 至 6 頁。以下同為原文件摘錄，並非完整可獨立執行程式；相關匯入、節點狀態與傳輸函式須由原專案提供。

### 10.1 Checksum 與 CMD 組包

```python
def _checksum(payload: str) -> int:
    cs = 0
    for ch in payload.encode('ascii'):
        cs ^= ch
    return cs


def build_cmd(seq: int, fwa: float, bwl: float, bwr: float) -> bytes:
    seq = seq % 65536
    fwa = max(-90, min(90, int(round(fwa))))
    bwl = max(-100, min(100, int(round(bwl))))
    bwr = max(-100, min(100, int(round(bwr))))
    payload = f"CMD,seq {seq},fwa {fwa},bwl {bwl},bwr {bwr}"
    cs = _checksum(payload)
    return f"<{payload},cs {cs:02X}>\n".encode()
```

`build_cmd()` 本身依協定將 `fwa` 限制於 ±90°；正常節點流程的 ±50° 限制位於呼叫它之前，見第 10.3 節。兩者屬不同層次，不應把此函式的 ±90° 當成現行系統正常送出的角度上限。

### 10.2 STA 解析與驗證

```python
def parse_sta(line: bytes) -> Optional[dict]:
    """解析一行 STA 封包，checksum 驗證失敗或格式不對回傳 None。"""
    try:
        text = line.decode('ascii', errors='strict').strip()
    except UnicodeDecodeError:
        return None
    if not (text.startswith('<') and text.endswith('>')):
        return None
    inner = text[1:-1]
    parts = inner.split(',')
    if not parts or parts[0] != 'STA':
        return None

    cs_value: Optional[int] = None
    kv_parts = []
    for part in parts[1:]:
        tokens = part.strip().split(' ', 1)
        if len(tokens) != 2:
            return None
        key, value = tokens
        if key == 'cs':
            try:
                cs_value = int(value, 16)
            except ValueError:
                return None
        else:
            kv_parts.append((key, value))

    if cs_value is None:
        return None

    payload = 'STA,' + ','.join(f'{k} {v}' for k, v in kv_parts)
    if _checksum(payload) != cs_value:
        return None

    return {k: v for k, v in kv_parts}
```

**整理註記：**此片段使用 `Optional`，需由原程式匯入。回傳字典中的值仍為字串，未在此處轉為整數。範例也未完整強制檢查所有欄位是否存在、數值範圍、重複欄位及 `cs` 必須位於末欄等規格；因此應視為原文件的實作摘錄，不宜描述成完整嚴格的協定驗證器。

### 10.3 送出前限制與序號遞增

```python
self.declare_parameter('max_steer_deg', 50.0)     # 實際生效之 fwa 上限，較協定之 ±90 更為嚴格
self.declare_parameter('max_wheel_speed', 100.0)

fwa = -self._latest_twist.angular.z * self._angular_scale
fwa = max(-self._max_steer_deg, min(self._max_steer_deg, fwa))   # 限制於 ±50

speed = self._latest_twist.linear.x * self._linear_scale
speed = max(-self._max_wheel_speed, min(self._max_wheel_speed, speed))

with self._seq_lock:
    seq = self._seq
    self._seq = (self._seq + 1) % 65536   # seq 遞增，超過 65535 後歸零

cmd = build_cmd(seq, fwa, bwl, bwr)
send_chunked(self._serial, cmd)
```

此片段展示轉向縮放與限幅、速度縮放與限幅、序號遞增，以及組包傳送。原文件未展示 `speed` 如何分配或換算為 `bwl`、`bwr`，本整理不補定其左右輪控制公式。

## 11. 傳輸速度與封包大小

來源：通訊協定文件第 6 頁。

### 11.1 原文件估算

UART 8N1 每傳送 1 byte 資料，包含 1 個起始位元、8 個資料位元及 1 個停止位元，共 10 bit。

| 項目 | CMD | STA |
| --- | --- | --- |
| 典型封包長度 | 約 40 bytes | 約 31 bytes |
| 含 UART framing 的位元數 | 約 400 bit | 約 310 bit |
| 每段大小 | 5 bytes | 5 bytes |
| 段數 | 8 段 | 7 段 |
| 文件所載段間延遲 | 2 ms | 1 ms |
| 文件估算的分段傳送時間 | 約 16 ms | 約 7 ms |
| 實際送出頻率（依來源） | 10 Hz | 5 Hz |
| 送出週期 | 100 ms | 200 ms |
| 文件估算的週期占比 | 16% | 3.5% |

原文件的 CMD 純線路傳輸時間計算為：

```text
400 bit ÷ 460800 bit/s ≈ 0.000868 s ≈ 0.87 ms
```

原文件的分段延遲估算為：

```text
CMD：8 × 2 ms = 16 ms
STA：7 × 1 ms = 7 ms
```

### 11.2 估算的適用範圍

**整理校核：**封包長度會隨序號位數、數值位數及負號而變動，40 bytes 與 31 bytes 是來源採用的估算值，不是固定長度。

若延遲僅發生在相鄰兩段之間，N 段只有 N−1 個間隔，CMD 與 STA 的延遲小計分別為 14 ms 與 6 ms；若最後一段送出後也延遲，才會得到原文件所列的 16 ms 與 7 ms。實際耗時還受串列寫入、緩衝及排程方式影響。由於來源未提供完整 `send_chunked()` 與 `startSend()`，此處保留原估算，並標註其計算假設尚待實作確認。

## 12. 校核與待確認事項

| 項目 | 整理結果 |
| --- | --- |
| 兩份文件的車輛對應 | 未明確證實為同一台車，分別保留來源脈絡 |
| 速度換算 | 依 200 cm／2.34 s 計算約為 3.08 km/h，原簡報約小了 10 倍 |
| 迴轉半徑 | 保留原文約 160 cm；原資料未進一步定義量測基準與方法 |
| 重量 | 約 2.2 kg，不含 Jetson Orin Nano |
| 原圖接線完整度 | 未完整呈現 Orin UART 與 PCA9685 控制介面接線 |
| 轉向上限 | 協定 ±90°、Orin 預設 ±50°、車 2 韌體 ±60°，須區分各層設定 |
| 輪速欄位 | -100～100 的物理單位與車速對應未定義 |
| 感測器狀態 | `S1` 現階段固定 -1，並非有效測距結果 |
| Checksum 範例 | 重新計算確認為 `6F` |
| 驗證失敗比例 | 3／約 5150 ≈ 0.0583%，可四捨五入為 0.06% |
| 程式碼完整度 | 原文件為片段，未提供完整解析、輪速分配及分段傳送實作 |
| 分段時間估算 | 保留來源 16 ms／7 ms，實際間隔數與耗時須回查完整程式 |

## 13. 來源頁碼對照

| 本文件內容 | 原始來源 |
| --- | --- |
| 小組成員 | AI自走車.pdf，第 1 頁 |
| 車體尺寸 | AI自走車.pdf，第 3 頁 |
| 軸距 | AI自走車.pdf，第 4 頁 |
| 迴轉半徑 | AI自走車.pdf，第 5 頁 |
| 車重 | AI自走車.pdf，第 6 頁 |
| 速度測試 | AI自走車.pdf，第 7 頁 |
| 接線圖 | AI自走車.pdf，第 8 頁 |
| UART 設定與封包符號、表一 | 車2_UART通訊協定與Checksum說明.pdf，第 1 頁 |
| CMD 欄位與安全限制、表二 | 車2_UART通訊協定與Checksum說明.pdf，第 2 頁 |
| STA 欄位、表三、Checksum 與實測紀錄 | 車2_UART通訊協定與Checksum說明.pdf，第 3 頁 |
| BMduino 程式碼 | 車2_UART通訊協定與Checksum說明.pdf，第 4 頁 |
| Orin 組包與解析程式碼 | 車2_UART通訊協定與Checksum說明.pdf，第 5 頁 |
| Orin 限幅、序號與傳輸估算 | 車2_UART通訊協定與Checksum說明.pdf，第 6 頁 |

本 Markdown 的圖片存於相鄰 `assets/` 資料夾；移動或分享文件時，請一併保留該資料夾。
