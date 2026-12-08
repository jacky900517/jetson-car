# 車道影片 Benchmark

Mac 入口：<http://127.0.0.1:8083>。使用剛訓練的 YOLO26n-seg，左側原始影格、右側同一影格的車道標線遮罩。影片與模型都在本機處理。

## 在 Mac 使用

```sh
cd /Users/Apple/MyCode/jetson-car
.runtime/yolo-export/bin/python lane-benchmark/server.py
```

現有環境已包含 PyTorch、Ultralytics、OpenCV、NumPy、psutil 與 ONNX Runtime。服務預設只監聽 `127.0.0.1:8083`，按 Ctrl+C 停止；不需要系統管理員權限。

1. 選擇影片，預設使用 `Mac GPU · PyTorch MPS`。
2. 「原速預覽」依影片時間戳播放；速度不足時會慢播，不丟棄待辨識幀。
3. 「全速 Benchmark」取消播放等待，盡快處理完整影片。固定同一支影片與設定，才能比較不同後端。
4. 可暫停、繼續、停止，再按開始從頭重跑。設定只在新一輪生效。
5. 完成或停止後，下方紀錄可下載 JSON 與逐幀 CSV；停止的部分結果會明確標為「已停止」。

預設來源為 `/Users/Apple/Datasets/jetson-car-lane/sources/` 內的兩支影片；將其他 MP4/MOV 放在資料夾後重啟即可列入，或以 `--video-dir` 指定另一個資料夾。原錄影是可變幀率，平均約 9 FPS，並非相機要求的 30 FPS。

預設權重：`/Users/Apple/Datasets/jetson-car-lane/training/yolo26n-lane-v1/weights/best.pt`，另支援同目錄的 `best.onnx`。可用 `--model`、`--onnx` 指定路徑。所有後端固定 NMS-free、640×640、batch 1；Mac 使用 FP32。這與訓練結束時的預設 NMS 驗證分支不同，詳見 `lane-training/README.md`。

## 指標定義

- **模型推論 FPS**：`1000 / 平均推論毫秒數`。計入 CPU→GPU、網路執行、同步與 GPU→CPU 輸出，MPS 會明確同步，不以排入佇列的時間冒充 GPU 耗時。
- **完整處理 FPS**：`總影格數 / 各影格處理秒數總和`。包含影片解碼、前處理、推論、遮罩後處理、原圖與遮罩繪製、JPEG 編碼；不含播放等待、暫停、HTTP 傳送或瀏覽器繪製。
- **推論 P95**：95% 的影格推論時間低於此數值；JSON/CSV 另有各階段平均、P50、P95 與原始逐幀時間。
- **瀏覽器更新 FPS**：這個分頁實際更新影像的速率。瀏覽器只取得最新影像，因此可能低於處理 FPS；伺服器仍辨識每個來源影格。
- **程序記憶體**：目前伺服器 RSS；不是 GPU 專用記憶體，也不是整台機器的總用量。

每次先載入模型並暖機 10 次，暖機及載入不計入統計；載入耗時另存在報告。固定 OpenCV／PyTorch／ONNX CPU 執行緒數為 2，預覽每側寬 640、JPEG 品質 85。使用共同前處理與遮罩解碼，方便未來比較 Orin。

報告位於專案 `.runtime/lane-benchmark/reports/`，不納入 Git 與日常同步。每份記錄包含影片和模型 SHA-256、硬體／軟體版本、輸入尺寸、門檻、後端、幀數、模式與結束狀態。影片不含真值標註，因此 FPS 與信心分數都不是辨識準確率。

關閉瀏覽器不會取消正在進行的影片測試；影片結束後自動停止並保存報告。每次只允許一個推論工作，另一個分頁也會看到同一輪狀態。

## 在 Orin 使用

入口：<http://100.101.163.127:8083>。Mac 保持連上 Tailscale，即可操作 Orin 的測試頁面。選擇 `Orin GPU · TensorRT`；看遮罩用「原速預覽」，量測速度用「全速 Benchmark」。影片解碼、推論、遮罩與 JPEG 都在 Orin 執行，Mac 只顯示網頁。

前景執行（關閉 SSH 或按 Ctrl+C 時停止）：

```sh
ssh orinnano-super
cd /home/jetson/project
bash lane-benchmark/run-orin.sh
```

在 Orin 終端機啟動背景服務（同一時間擇一方式，避免重複占用 8083）：

```sh
systemd-run --user --unit=lane-video-benchmark --collect \
  --property=WorkingDirectory=/home/jetson/project \
  /bin/bash /home/jetson/project/lane-benchmark/run-orin.sh
```

這是使用者的臨時服務，不需要 sudo，未設定開機自動啟動。已執行時用 `systemctl --user status lane-video-benchmark` 查看、`systemctl --user restart lane-video-benchmark` 重啟、`systemctl --user stop lane-video-benchmark` 停止。重開機或停止後，重新執行上面的背景啟動指令。日誌用 `journalctl --user -u lane-video-benchmark -n 50 --no-pager` 查看。

需要 NumPy、OpenCV、psutil、TensorRT 10 與 CUDA runtime；單用 TensorRT 後端不需要 PyTorch，這台 Orin 已具備所需依賴。現有 `yolo-preview/inference.py` 提供共用 TensorRT 執行器與遮罩還原，這個頁面不啟動相機、UART 或馬達。

影片平均 FPS 與片長優先從 `ffprobe` 讀取，避免 Orin 的 OpenCV 4.8 將可變幀率影片誤報為固定 8.33 FPS。服務會尋找 PATH 或專案 `.runtime/ffmpeg/usr/bin/ffprobe`；缺少工具時才退回 OpenCV 的估計值。這台 Orin 已在專案內解壓所需套件，沒有安裝或覆寫系統套件。重建這個獨立工具目錄時，可在 Orin 執行：

```sh
mkdir -p /home/jetson/project/.runtime/ffmpeg/packages
cd /home/jetson/project/.runtime/ffmpeg/packages
apt-get download ffmpeg libavdevice58 libsrt1.4-openssl
for package in *.deb; do dpkg-deb -x "$package" ..; done
```

`ffprobe` 子程序會使用這個目錄的共享程式庫，不更動系統的 PATH 或 library 設定。實際播放仍依每一幀時間戳進行。

### 模型與影片

同步只傳送原始碼與說明。影片、權重、報告、TensorRT engine 另外管理，不納入日常同步。

- 影片：`/home/jetson/project/.runtime/lane-benchmark/videos/`，兩支來源與 Mac SHA-256 一致。
- ONNX、engine、建置紀錄：`/home/jetson/project/.runtime/lane-benchmark/models/yolo26n-lane-v1/`。
- 報告：`/home/jetson/project/.runtime/lane-benchmark/reports/`，網頁可下載 JSON 與 CSV。
- 轉換品質檢查：`/home/jetson/project/.runtime/lane-benchmark/validation/tensorrt-parity.json`。

engine 必須在目標 Orin 建置。這次使用自訓練 `best.onnx`（NMS-free、batch 1、640×640），SHA-256 為 `b8f79fc95ca32a7db33b4f66f42f8288ffe684405cf2d6bd606975eeb1df8b42`。建置指令為：

```sh
cd /home/jetson/project/.runtime/lane-benchmark/models/yolo26n-lane-v1
/usr/src/tensorrt/bin/trtexec --onnx=best.onnx \
  --saveEngine=best.fp16.building.engine --fp16 --skipInference \
  --builderOptimizationLevel=3 --memPoolSize=workspace:1024
```

驗證後才將產物改名為 `best.fp16.engine`。相鄰的 `best.fp16.build.json` 保存來源與 engine SHA-256、TensorRT 版本、建置指令及精度；每次測試會驗證 engine 雜湊並將紀錄放進 JSON。更換模型時必須重新建立對應的 engine 和建置紀錄，不能沿用舊紀錄。沒有建置紀錄時不會猜測精度。

`--fp16` 允許 TensorRT 使用 FP16，也可能保留部分 FP32 層。TensorRT 的 FP16 與 Mac FP32 比較屬於各平台部署速度，不能直接解釋為硬體算力差異。每次 Orin 測試另外以唯讀方式記錄當時的 `nvpmodel -q` 電源模式，不修改功耗或時脈設定。

本次 TensorRT 10.3 建置耗時約 8 分 35 秒，engine 為 9,129,828 bytes（8.71 MiB），SHA-256 為 `020dda0a263224e53aa2ccdb756d9ab71f2232c02bc60926d45b39ebcd7008cd`。建置只需做一次；之後直接載入。較高最佳化等級會花更多時間選擇運算方式，詳見 [NVIDIA 建置效能說明](https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/performance/builder-performance.html)。

30 張驗證影像與 ONNX FP32 比較：輸出皆為有限數值；聯集遮罩 IoU 平均 0.99850、最低 0.98900。29/30 張的實例數一致；第 3 張有一個分數由 0.2528 降為 0.2471，跨過 0.25 門檻，該張聯集遮罩 IoU 仍為 0.99788。這是轉換前後的一致性檢查，不是與人工標註比較的辨識準確率。

## 驗證

```sh
.runtime/yolo-export/bin/python -m unittest discover -s lane-benchmark -v
node --check lane-benchmark/app.js
```

7 項測試在 Mac 與 Orin 都通過，涵蓋暖機排除、逐幀完整性、解碼中斷、暫停／繼續、單一工作限制、停止保存部分結果、統計公式、跨來源操作、過期影像拒絕、engine 建置紀錄雜湊不符，以及可變幀率影片時間資訊。實際 GPU 效能另外用網頁及真實影片測量。

2026-10-21 在 Apple M4 實測，FP32、信心門檻 0.25、暖機 10 幀、完整影片逐幀處理：

| 影片／後端 | 幀數 | 推論 FPS | 完整處理 FPS | 推論 P95 |
| --- | ---: | ---: | ---: | ---: |
| `094212`／MPS | 214 | 99.6 | 64.3 | 11.3 ms |
| `094212`／ONNX CPU | 214 | 41.2 | 33.5 | 28.1 ms |
| `094409`／MPS | 265 | 99.4 | 55.8 | 10.8 ms |

以上為當次全速測試，速度會隨負載與影片中的遮罩量變動。另確認 Mac 原速播放的暫停／繼續、頁面重載後讀回結果、JSON/CSV 下載，以及相同首幀 MPS 與 ONNX 的聯集遮罩 IoU=1.0。

同日在 Orin Nano Super 實測，TensorRT 10.3、FP16 mixed、MAXN_SUPER（模式 2）、未鎖定時脈、信心門檻 0.25，完整影片全速處理：

| 影片／後端 | 幀數 | 推論 FPS | 完整處理 FPS | 推論 P95 | 程序 RSS |
| --- | ---: | ---: | ---: | ---: | ---: |
| `094212`／TensorRT | 214 | 55.8 | 19.0 | 18.9 ms | 512 MiB |
| `094409`／TensorRT | 265 | 55.6 | 14.6 | 19.2 ms | 557 MiB |

報告 ID 分別為 `20261021T071554Z-bb7145a7`、`20261021T071607Z-99f64398`；JSON 與逐幀 CSV 已下載驗證幀數。Mac 留存副本於 `.runtime/lane-benchmark/orin-reports/`，engine、建置紀錄與轉換驗證副本在 `.runtime/lane-benchmark/orin-model/`。首輪 `20261021T071154Z-ab7120d2` 使用 OpenCV 舊片長資訊；推論逐幀完整，但比較時使用後面兩份已修正片長的報告。

第二支影片的平均每幀耗時為推論 18.0 ms、遮罩處理 21.1 ms、繪製 12.1 ms、解碼 8.7 ms、前處理 4.4 ms、JPEG 4.3 ms。完整速度同時受 CPU 處理影響，因此低於純模型推論 FPS。來源約 9 FPS，現有速度足以逐幀原速預覽；數字不代表相機擷取或車輛控制迴圈已經驗證。
