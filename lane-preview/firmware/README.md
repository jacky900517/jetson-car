# 車 2：v2.4.0-DUAL 與 v2.3.0-DUAL

## v2.3.0-DUAL NOFAULT（實車原本的版本）

檔案：`car2_dual_motor_v2_3_0_nofault_uart/car2_dual_motor_v2_3_0_nofault_uart.ino`。原檔原本放在 `~/Downloads`，2026-11-05 已不在，由 v2.4.0 還原那四處修改得回；用 HT32（FQBN `HT32:HT32:BM53A367A`）編譯後，與 BMduino Flasher 保存的 11/2 建置 `~/Library/Application Support/BMduino Flasher/Builds/20261102-153401-56c08a/` 的 `.bin` SHA-256 完全相同，可直接燒錄任一個。

## v2.4.0-DUAL NOFAULT（2026-11-05）

檔案：`car2_dual_motor_v2_4_0_nofault_uart/car2_dual_motor_v2_4_0_nofault_uart.ino`，由 `~/Downloads` 的 v2.3.0-DUAL NOFAULT（實車目前燒錄的版本）修改；已用 Mac 的 Holtek HT32（FQBN `HT32:HT32:BM53A367A`）編譯成功，產物在 `.orin-sync/build-v2.4.0/`，不隨原始碼同步。

- **右轉上限 115° → 124°（`SERVO_RIGHT_DEG`）**：直行要打 +10～+16（舵機約 69.7°），所以原本右打滿離正中只有約 45°，左打滿（15°）約 55°。124° 與左邊對稱。左邊與中心（65°）不變，指令右半邊變成每單位 59/127°（左半邊 50/127°）。
- **只在前進時套用左右輪速差**：用反轉煞車時兩輪同樣占空比，不再讓外側輪反轉得比較多（邊轉邊煞時會把車往外推）。
- **查詢版本 `CAR2-UART,1,2.4.0-DUAL`**：Jetson 的 `vehicle.py` 接受 2.3.0-DUAL 與 2.4.0-DUAL，連上的版本記在狀態與每輪紀錄的 `firmware`。

Jetson 實際用到的右轉角度由 `vehicle.py` 的 `RIGHT_LIMIT_DEG` 決定（目前 115°）：2026-11-05 用 124° 跑時轉彎有喀喀聲，使用者判斷打太滿，主機改回 115°，韌體不用重燒；改回後就沒有喀喀聲了。

燒錄後架高前輪，用 iPhone App 打右滿舵（BLE 的速差固定為 0，只看轉向）：輪子到底時舵機不應持續嗡嗡作響或抖動；若會，改回 120 左右再燒錄。`MOTOR_A_IS_LEFT` 仍未架高確認，下一輪由紀錄判斷：方向正確時，右打滿的外側輪會比轉彎本身需要的更快。

## v2.3.0-DUAL

對應 BM53A367A / BMduino-UNO / HT32F52367。此版支援 iPhone BLE 直連與 Jetson UART，保留原雙馬達、舵機、編碼器與速度斜坡配置。

**實體啟動 A1 與急停 D10 完全不參與韌體控制**：不設定模式、不讀取電位、不掛中斷。兩個開關可保持接線，按下、放開或跳動都不會透過韌體改變控制狀態。若另有直接切斷電源的硬體接線，其電氣效果不受韌體控制。

## 檔案與燒錄

下載：[v2.3.0-DUAL 韌體](http://100.101.163.127:8081/firmware/car2_dual_motor_v2_1_0_uart.ino)。為保留下載入口，專案內檔案與資料夾名稱仍含 `v2_1_0`；實際查詢版本為 `CAR2-UART,1,2.3.0-DUAL`。

1. 在 Arduino IDE 開啟 `.ino`，選擇 Holtek HT32 的 BM53A367A（非 IAP），FQBN `HT32:HT32:BM53A367A`。
2. 函式庫：Adafruit PWM Servo Driver、Adafruit BusIO、BM7701-00-1；Wire 來自板卡套件。
3. 關閉馬達電源後，使用既有燒錄方式上傳，再重新啟動板子。上電保持鎖定。
4. iPhone 使用本專案 `ios/501B-iPhone` 的 **1.3.0（build 5）**。新版 App 只接受 T v3 狀態，舊版 App／韌體不可混用。
5. 若使用 Jetson 網頁，需重新啟動配套服務以載入新版 `vehicle.py`；同步原始碼不會自動重啟服務或燒錄。

## 接線

UART：115200、8N1、3.3 V TTL、共地。Jetson Pin 8/TX → BMduino D0/RX；Jetson Pin 10/RX ← BMduino D1/TX；Jetson Pin 6/GND ↔ BMduino GND。不可用 RS-232／5 V TX，不需相接供電腳。

Jetson 預設裝置 `/dev/ttyTHS1`。BM7701 沿用原本 Serial3 接線，BLE 名稱 `BMC_CAR`，服務 FFF0、通知 FFF1、Write Without Response FFF2。馬達 D8/D9、工作燈 A0、PCA9685/Wire1 不變。方向按鍵仍不參與行車。

## iPhone 操作

1. 先在 Jetson 網頁中斷 UART，再用 App「連線到車子」。
2. App 完成 BLE 服務設定後傳送一次握手，持續送中立；300 ms 中立確認後顯示就緒。
3. 按「啟用操作」後才接受螢幕搖桿或手把油門。R2 前進、L2 後退、左搖桿轉向，○ 停止鎖定。
4. 停止／逾時後，按「中斷連線」再按「連線到車子」，等待就緒後重新按「啟用操作」。不需按車上開關。
5. App 離開前景、手把失聯或狀態失效會停用油門；重新連線不會自動恢復油門。實體急停不再提供韌體停車功能，使用 App 的「停止鎖定」。

## Jetson 網頁操作

開啟 [控制頁](http://100.101.163.127:8081)，先中斷手機 BLE，再按「連接 UART」。新版握手後須收到連續 300 ms 中立指令才就緒；道路雙線與新鮮度合格後，由使用者按「開始自走」。停止後中斷再連接 UART，然後重新按「開始自走」。

首次測試先架高車輪，確認前進、轉向與軟體停止；PWM 命令不是實測車速，零輸出也不代表車體已靜止。

## 控制來源與停止

- 同一時間只有 BLE 或 UART 其中一個來源能送行車命令。另一來源的移動命令不會改變輸出，也不能延長目前來源的心跳。
- 新 UART session 的 H 或新 BLE 連線後的第一次 H 才能申請控制權；取得後仍需新中立指令確認。BLE 服務探索本身不啟動中立計時。
- 忙碌時拒絕其他來源接管。切換方式為先中斷目前來源，再重新連接目標來源。BLE 握手即使被拒絕，也需斷線重連才能再申請。
- BLE 斷線釋放其控制權。Jetson 中斷時傳送 D 釋放其 session；若線路已中斷，超過 300 ms 未收到目前來源的新 M 後釋放陳舊控制權。舊連線的 M 或重複 H 不能自動重新啟動。
- 任一來源的軟體 S，以及 UART 的 `!`，皆可立即關閉馬達 enable 並鎖定；停止本身不自動重新解鎖。
- 保留 300 ms 命令逾時、200 ms 主迴圈延遲、PCA/I2C 硬體故障鎖定。韌體看門狗在主迴圈內執行，並非獨立硬體看門狗。
- Jetson 保留失去雙線、影像／UART 逾時、網頁心跳中斷、停止相機等停車條件。沒有障礙物偵測或實測速度閉環。
- BM7701 同步初始化只在 setup、馬達關閉時使用；行駛中的 BLE 接收與狀態傳送有工作量上限，不等待模組回覆。BLE 初始化失敗時仍可使用 UART。

## BLE 協定

FFF2 的命令固定 3 bytes：H=`48 00 00`（每次 BLE 連線只接受一次握手）、M=`4D throttle steer`、S=`53 00 00`、Q=`51 00 00`。M 中立為 `4D 80 80`，油門與轉向 ±6 為死區。

FFF1 的 T 狀態固定 16 bytes：`54 03 state reason flags direction output angle encoderA[4] encoderB[4]`。編碼器為小端序 32-bit，App 以有號值顯示。direction 為 127/128/129；angle=255 表示尚未設定。

flags：bit0 BLE 實體連線、bit1 保留為零、bit2 PCA 正常、bit3 BLE 擁有控制權、bit4/5 編碼器輪詢。App 只有在 state=2、reason=1 且低四位=0x0D 時才允許使用者啟用油門。狀態約每 100 ms 回報，Q 可要求回報。

## UART 協定

沿用 C2-UART/1：`@C2,1,TYPE,session,seq,throttle,steer*CRC\n`，LF 結尾。CRC16-CCITT-FALSE 計算 C2 本體，不含 @、*、CRC 或 LF。

TYPE：H 建立新 session、M 行車／中立心跳、S 停止、Q 查詢、D 釋放目前 UART session。非 M 的 throttle/steer 必須為 128；H 序號必須為零。只有 session 相符、16-bit 序號前進 1–32767 的 M 才接受。D 必須符合目前 session；其他 session 的 S 仍可停止。CRC 與 session 不提供身分認證或加密。

回報：`@S2,1,session,seq,state,reason,flags,dir,pwm,angle,encoderA,encoderB*CRC\n`。bit0 表示 UART 擁有控制權、bit1 保留零、bit2 PCA 正常、bit3 BLE 擁有控制權、bit4/5 編碼器輪詢。Jetson 同時檢查狀態、控制權、回報新鮮度及 M 序號確認。

共用 state：0 鎖定、1 等待中立、2 就緒。reason：0 上電、1 正常、3 遠端停止、4 斷線、5 命令逾時、6 控制來源更換、7 主迴圈延遲、8 硬體故障；2、9 保留且不再使用。

## 驗證方式

Mac 韌體模擬：`cd /Users/Apple/MyCode/jetson-car/lane-preview && ../.venv/bin/python -m unittest -v test_vehicle.py`。

Mac App 協定測試：在專案根目錄執行 `swift test --package-path ios/501B-iPhone --scratch-path .orin-sync/ios-swift-tests`。

Orin 完整模擬：`cd /home/jetson/project/lane-preview && python3 -m unittest -v && gjs test_ui.js`。使用模擬 UART、GPIO 與測試影像，不操作實體相機或馬達。

目標板編譯使用 Mac 已安裝的 Holtek HT32 1.3.0；產物保存在 `.orin-sync/build-v2.2.0/`，不隨原始碼同步。編譯及模擬不能取代 BM7701 實際配對、燒錄與架高車輪測試。

## 左右輪速差（v2.3.0 新增）

UART `M` 封包可加第 8 欄 `diff`（0–100）：`@C2,1,M,session,seq,throttle,steer,diff*CRC`。7 欄封包與 BLE 的 diff 一律為 0，iPhone App 行為不變。

韌體依實際轉向量分配兩輪：`delta = 速度 × diff% × |轉向| / 127`，外側輪 `+delta`、內側輪 `−delta`（限 0–255，再乘 `PWM_OUT_MAX`）。直行或 diff 為 0 時兩輪相同。狀態回報的 PWM 仍是基準速度，不是單輪值。

`MOTOR_A_IS_LEFT`（預設 1）指定馬達 A 是否為左後輪。架高後輪、開啟速差並右轉時，**左輪應轉得比右輪快**；相反時改為 0 後重新燒錄。Jetson 的 `vehicle.py` 接受 `CAR2-UART,1,2.3.0-DUAL` 與 `2.4.0-DUAL`，其他版本 8081／8082／8084 都無法連接 UART。
