# YOLO26n 車道線分割訓練

在 Mac 使用 Apple GPU（MPS）微調 `yolo26n-seg.pt`。本目錄只處理資料轉換與訓練，不啟動相機、UART、馬達或 Orin 服務。

## 資料位置與規則

目前資料放在 `/Users/Apple/Datasets/jetson-car-lane/`，位於原始碼專案以外，不會經由 Mac → Orin 日常同步傳送。

- `images/<影片 ID>/`：使用者挑選的原始 PNG 與 Labelme JSON，轉換程式不修改它們。
- `yolo-v1/`：第一版 YOLO 資料快照，含 `data.yaml`、`images/`、`labels/`、來源 JSON 與 SHA-256 清單。
- `weights/`：官方預訓練權重。
- `training/<訓練名稱>/`：訓練設定、指標、圖片、`weights/best.pt` 與 `weights/last.pt`。
- `logs/`：各次執行的完整日誌。

類別只有 `lane`，類別編號為 0。每個白線多邊形是一個獨立 instance。沒有標線但已檢查的圖片必須有 `shapes: []` 的 JSON；缺少 JSON 的圖片不會被當成背景。

2026-10-21 第一版共 62 張圖片、109 個多邊形：

| 子集 | 影片 | 圖片 | Instances |
| --- | --- | ---: | ---: |
| train | `20261020T094409Z-53149fba` | 32 | 49 |
| val | `20261020T094212Z-ca68e0ed` | 30 | 60 |

按整段影片分組，避免相鄰幀分到兩個子集。這是同場地兩次錄影的初步驗證；尚無獨立測試集，不能視為不同場地、光線或完整自走能力的評估。

## 自動初稿與人工檢查

8084 錄影的原始畫面以每秒 2 幀抽成 PNG 後，可先產生 Labelme 初稿再人工修正：

```sh
cd /Users/Apple/MyCode/jetson-car/lane-training
../.runtime/yolo-export/bin/python draft_labels.py --min-area 250 \
  /Users/Apple/Datasets/jetson-car-lane/images/<影片 ID>
```

- 初稿使用與 8084 相同的 HSV＋局部對比遮罩（`cv-drive/lane_cv.py` 的 `white_mask`），每個白色區塊一個 `lane` 多邊形。已存在的 JSON 一律不覆寫。
- 初稿 JSON 帶 `draft` 紀錄與 `flags: {"已檢查": false}`。`開始標註.command` 以 `--flags 已檢查` 開啟 Labelme，右側 Flags 可勾選。
- **修正完一張就勾「已檢查」**。`prepare_dataset.py` 只採用沒有 `draft` 紀錄的 JSON（例如第一版人工標註），或已勾「已檢查」的初稿；未檢查的初稿略過並列出數量，該影片完全沒有已檢查圖片時拒絕輸出。
- 常見修正：刪除背景雜物與反光區塊、補畫太遠或太暗的白線、把 V 形／交叉處黏在一起的線拆成各自的多邊形、沒有白線的圖刪光多邊形（保持空白並勾已檢查）。

## 轉換

使用現有 Mac 環境 `/Users/Apple/MyCode/jetson-car/.runtime/yolo-export/bin/python`。需要 Pillow；訓練另外使用已安裝的 PyTorch 與 Ultralytics。

```sh
cd /Users/Apple/MyCode/jetson-car
.runtime/yolo-export/bin/python lane-training/prepare_dataset.py \
  --source /Users/Apple/Datasets/jetson-car-lane/images \
  --output /Users/Apple/Datasets/jetson-car-lane/yolo-v1 \
  --train-video 20261020T094409Z-53149fba \
  --val-video 20261020T094212Z-ca68e0ed
```

輸出目錄已存在時會拒絕覆寫。修正標註後改用 `yolo-v2` 等新目錄，以保留舊訓練的資料來源。轉換會檢查圖片尺寸、標籤、多邊形有效性、圖片與 JSON 配對，以及跨子集的相同圖片；保留每個 instance，將座標依原圖寬高正規化到 0–1。

`data.yaml` 的 `path` 指向目前 Mac 位置，搬到另一台訓練機時只需改成當地資料集根目錄。

## 訓練

先以 `--epochs 3` 和獨立名稱試跑，再從同一份官方預訓練權重開始正式訓練。例如：

```sh
cd /Users/Apple/MyCode/jetson-car
.runtime/yolo-export/bin/python lane-training/train.py \
  --data /Users/Apple/Datasets/jetson-car-lane/yolo-v1/data.yaml \
  --model /Users/Apple/Datasets/jetson-car-lane/weights/yolo26n-seg.pt \
  --project /Users/Apple/Datasets/jetson-car-lane/training \
  --name yolo26n-lane-v1 \
  --epochs 100 --batch 4 --device mps
```

相同名稱已存在時會拒絕啟動，避免覆寫結果。首次缺少權重時由 Ultralytics 從官方來源下載。

預設為 640 輸入、MPS、batch 4、FP32、AdamW、最多 100 epochs、驗證指標連續 20 epochs 無改善即提早停止。使用輕微旋轉、平移、縮放、亮度變化及水平翻轉；停用 Mosaic、MixUp、Copy-Paste 與上下翻轉。遮罩標籤採 `mask_ratio=2`。這些是第一版的起始設定，並非已搜尋出的最佳超參數。

保留 Ultralytics 的 `args.yaml`、`results.csv`、`results.png`，另外記錄 `environment.json` 與 `metrics.json`。非有限損失值會中止訓練。請使用分割遮罩的指標評估，並實際檢查錯誤案例；框的 mAP 不能代替遮罩品質。

訓練時保持 Mac 喚醒並接上電源。MPS 訓練速度不能代表 Orin 推論速度。訓練完成後，先在 Mac 驗證模型；部署時另外傳送權重或 ONNX，在目標 Orin 建立 TensorRT engine，並實測 FPS 與遮罩結果。

## 第二版（8084 視角）訓練設定

資料 `yolo-v2`：8084 原始畫面 640×480，訓練 `20261028T095651Z-4219e043`（209 張／393 instances），驗證 `20261028T095423Z-739d42e9`（151 張／285 instances），全部人工檢查。從官方 `yolo26n-seg.pt` 重新微調，不接續 v1（v1 為 8082 寬幅視角）。

| 參數 | v1 | v2 |
| --- | --- | --- |
| epochs／patience | 100／20 | 150／30 |
| batch | 4（MPS） | 16（RTX 5080，CUDA，AMP） |
| hsv_v | 0.3 | 0.45（隧道、暗處） |
| translate／scale | 0.05／0.15 | 0.1／0.25（坡道、車身晃動） |
| perspective | 0 | 0.0005（上下坡視角） |

其餘與 v1 相同：640 輸入、AdamW lr0 0.001 cosine、fliplr 0.5、無 Mosaic／MixUp、`mask_ratio=2`、seed 42。CUDA 上 AMP 自動開啟，MPS 維持 FP32。

```sh
python lane-training/train.py \
  --data <資料夾>/yolo-v2/data.yaml --model <資料夾>/weights/yolo26n-seg.pt \
  --project <資料夾>/training --name yolo26n-lane-v2 \
  --epochs 150 --patience 30 --batch 16 --device 0 --workers 8 \
  --hsv-v 0.45 --translate 0.1 --scale 0.25 --perspective 0.0005
```

2026-10-29 結果（WSL、RTX 5080、PyTorch 2.14.1+cu130）：98 epochs 提早停止，最佳 epoch 68，約 9 分鐘。驗證 151 張／285 instances：Mask mAP50 0.994、Mask mAP50–95 0.859（v1 為 0.863／0.619，但視角與資料不同，不能直接比較）。NMS-free 分支逐圖前景 IoU 平均 0.927、最低 0.575。弱點：暗處整條漏檢（frame043）、遠處水平線漏檢、少數白色雜物誤判；另有遠處白線模型有預測但標註未畫，標註一致性需注意。結果在 `training/yolo26n-lane-v2/`（含 `inspection-nms-free/`）。驗證影片與訓練影片同日同場地，分數偏樂觀，需以獨立影片及 8084 實跑確認。

RTX 50 系列（Blackwell）需要支援 CUDA 12.8 以上的 PyTorch；Ultralytics 版本與 Mac 相同（8.4.183），避免匯出格式差異。

## 第三版（木板反例，2026-11-02）

坡道旁的淺色木板被 v2 分割成車道線（與白線組成假雙線、形成假路口折角與假虛線），木板過曝時飽和度約 20–24，白線在暖光下可達 28–47，無法用顏色門檻區分，因此加入反例重新訓練。

- 新資料：8084 錄影 `20261102T074058Z-6601ea9c`（33 張）、`20261102T081655Z-721be530`（37 張）、`20261102T092857Z-bb8dc363`（21 張），坡腳、坡上與捷徑平台有木板的畫面每 2 幀取 1。初稿為 v2（信心 0.25）找到的線，以接觸的 HSV＋對比白塊補齊，再扣除木板（米黃色相、過曝的種子區域向外延伸到相連的較暗米黃像素）；畫面上方 15% 只保留由 15–45% 高度推算的線條延續。v2 漏掉白線的 5 張不收，疊圖檢查後另刪 6 張。JSON 的 `review` 註明由 Claude 以疊圖檢查（已勾已檢查）；畫面最下緣的白線末端偶有短缺。
- 資料 `yolo-v3`：訓練 `4219e043`＋`721be530`＋`bb8dc363`（267 張／483 instances），驗證 `739d42e9`＋`6601ea9c`（184 張／361 instances，6601ea9c 的木板畫面未參與訓練）。
- 從 `yolo26n-lane-v2/weights/best.pt` 微調，其餘設定同 v2，60 epochs、batch 16。WSL RTX 5080（`ssh wsl-train`，訓練包 `lane-v3-bundle/run-wsl.sh`）6.8 分鐘。結果在 `training/yolo26n-lane-v3/`；Mac MPS 同時試跑後中止，留在 `yolo26n-lane-v3-mps-stopped/`。

| 同一驗證子集 | v2 Mask mAP50／50–95 | v3 Mask mAP50／50–95 |
| --- | --- | --- |
| `739d42e9`（v2 原驗證，151 張） | 0.994／0.872 | 0.993／0.875 |
| `6601ea9c`（木板，33 張） | 0.685／0.513 | 0.685／0.584 |

木板子集兩者 Recall 同為 0.684，主要來自標註把同一條白線切成數段，不代表漏檢。以 Orin TensorRT engine、cv-drive 信心 0.45 直接量木板像素：未參與訓練的 `6601ea9c` 中，坡腳與坡上有木板的幀 v2 有 24 幀誤標超過 200 像素、v3 為 0（剩下 5 幀是起點暖光白線，兩版相同）；整體車道遮罩像素量相近。三段錄影整圈的 v2／v3 `lane_cv` 重播比較未完成即依使用者要求直接部署。

engine：`/home/jetson/project/.runtime/lane-benchmark/models/yolo26n-lane-v3/`，ONNX SHA-256 `bda9667f…aaa`，TensorRT 10.3、FP16，建置 662 秒，engine 9,301,100 bytes，SHA-256 `d8ff05e3…8f46`（完整值見 `best.fp16.build.json`）。

## 檢查預測遮罩

```sh
cd /Users/Apple/MyCode/jetson-car
.runtime/yolo-export/bin/python lane-training/inspect_model.py \
  --data /Users/Apple/Datasets/jetson-car-lane/yolo-v1/data.yaml \
  --model /Users/Apple/Datasets/jetson-car-lane/training/yolo26n-lane-v1/weights/best.pt \
  --output /Users/Apple/Datasets/jetson-car-lane/training/yolo26n-lane-v1/inspection
```

以信心門檻 0.25、原圖大小遮罩，檢查全部驗證圖片。輸出等距挑選的 `representative.jpg`、前六張最低遮罩重疊率的 `lowest_iou.jpg`，以及每張圖片的 `inspection.json`。圖的左邊為 Labelme 標註、右邊為模型預測。這裡的 IoU 將同圖所有 instance 合併成前景，僅用來找出值得檢查的圖片，不能代替 instance segmentation 的 mAP。

加上 `--nms-free` 並使用另一個輸出目錄，可檢查與下方 ONNX 相同的 one-to-one 分支；不加時沿用訓練驗證的預設分支。兩種模式都明確使用 640×640 letterbox 輸入。

## 第一版結果與 ONNX

2026-10-21 已在 Apple M4、24 GB 記憶體的 Mac 完成 `yolo26n-lane-v1`：MPS、100 epochs、訓練迴圈約 10 分 29 秒。`weights/best.pt` 約 6.60 MB，ONNX FP32 約 11.14 MB。

| 驗證設定 | Mask mAP50 | Mask mAP50–95 |
| --- | ---: | ---: |
| 訓練完成時的原生驗證，預設 NMS 分支 | 0.8633 | 0.6189 |
| ONNX，NMS-free 分支、固定 640×640、batch 1 | 0.8110 | 0.5752 |

兩者皆使用同一支保留的驗證影片（30 張、60 instances），沒有獨立測試集。圖像檢查顯示一般直線與緩彎已有可用的遮罩，但近距離大彎道有明顯漏檢。下一輪應補充這類畫面，並保留新的獨立影片作測試；目前結果不代表已通過自走車道路測試。

結果根目錄為 `/Users/Apple/Datasets/jetson-car-lane/training/yolo26n-lane-v1/`：

- `metrics.json`：原生最佳權重的驗證結果。
- `inspection/`、`inspection-nms-free/`：兩種分支的圖片對照與逐圖紀錄。
- `weights/best.onnx`、`export.json`：固定輸入 ONNX、大小、SHA-256 與介面資訊。
- `onnx-validation/metrics.json`：ONNX 的實際分割驗證結果。
- `onnx-parity.json`：30 張圖片在同樣設定下比對 PyTorch CPU 與 ONNX Runtime CPU；信心門檻 0.25，偵測數一致，遮罩逐像素完全相同，框與分數最大絕對差約 0.000733。

匯出指令（會寫入權重旁的 `best.onnx`）：

```sh
cd /Users/Apple/MyCode/jetson-car
.runtime/yolo-export/bin/yolo export \
  model=/Users/Apple/Datasets/jetson-car-lane/training/yolo26n-lane-v1/weights/best.pt \
  format=onnx imgsz=640 batch=1 dynamic=False simplify=True opset=17 device=cpu nms=False
```

本次使用 Ultralytics 8.4.183、PyTorch 2.14.1。此版本的 `nms=None` 與 `nms=False` 會選到不同的偵測分支；比對 ONNX 時，原生 `predict()` 也必須明確指定 `nms=False`、`rect=False`。不要直接以預設原生驗證的較高分數代表 ONNX 的表現。

ONNX 輸入為 `images [1,3,640,640]`，輸出為 `output0 [1,300,38]` 與 `output1 [1,32,160,160]`，類別為 `{0: lane}`。已通過 ONNX graph 與 Mac CPU 推論比對，尚未在 Orin 建立或測試 TensorRT engine。現有 `yolo-preview` 使用 `lane marking` 類別與另一份模型資訊，接入時需要另行調整，不能直接覆寫現有 engine。

## 本機驗證

```sh
cd /Users/Apple/MyCode/jetson-car
.runtime/yolo-export/bin/python -m unittest discover -s lane-training -v
```

測試包含座標正規化、邊界、非法多邊形、同類多 instance、已審核空標註、來源保留、禁止覆寫，以及跨子集重複圖片與未標註圖片的拒絕。

官方文件：[分割訓練](https://docs.ultralytics.com/tasks/segment/)、[MPS 訓練](https://docs.ultralytics.com/modes/train/#apple-silicon-mps-training)。
