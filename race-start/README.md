# 圈數賽起跑旗標（Pi 中控台 → 每台車）

中控台（Raspberry Pi 5，`pi5@192.168.0.149`，程式在 `~/race_console/pi/server.py`，systemd 服務 `race-console`，埠 8080）上放一個「旗標」：圈數賽綠燈前是 `0`，綠燈亮起變 `1`，按停止／重置回 `0`。每台車不管自己怎麼實作起步，只要在起跑線上讀這個旗標，讀到 `1` 就起跑，不需要安裝任何東西。

## Pi 端：在現有 `server.py` 加 `/go`

中控台原本就有 `/api/state`（JSON，含 `status`、`go_ms`）和看板上的三盞燈倒數動畫（`board.html`，大螢幕 kiosk 已在跑），所以只要加一個純文字網址。補丁在 `pi-server-go.patch`，對 `~/race_console` 做三件事：

- `pi/server.py` 加 `/go` 與 `/sign` 路由。
- 新增 `pi/static/sign.html`。
- **移除舊的 UDP 廣播起跑方式**：刪掉 `StartSignal` 類別、所有廣播呼叫與 `--signal-port` 參數，並刪除 `nano/race_start.py`。綠燈後車端只有 `/go` 一種訊號。倒數、燈板、看板、排名都不受影響。

| 網址 | 回應 |
| --- | --- |
| `GET http://192.168.0.149:8080/go` | `1` = 圈數賽綠燈已亮（`mode == laps` 且 `status == running`）；停止（`finished`）、重置（`idle`）、倒數中都是 `0` |
| `GET http://192.168.0.149:8080/go?practice=1` | 燈號練習的「播放起跑流程」跑到綠燈（或直接按「綠燈」）也回 `1`；「結束練習」回 `0`。正式旗標不受練習影響 |
| `GET http://192.168.0.149:8080/sign` | 只有三盞燈的全螢幕頁：倒數時紅燈逐顆亮，綠燈那一刻三盞燈全滅、顯示 GO 與已起跑時間；停止顯示「比賽結束」；燈號練習也會跟著亮。下方同時顯示 `/go` 目前的值。手機或另一台螢幕都可開，時間基準與看板、燈板相同 |

套用步驟（在 Pi 上，`race-console` 是系統服務，重啟需要 sudo）：

```sh
cd ~/race_console
patch -p2 < ~/pi-server-go.patch
rm -rf nano                           # 舊的 UDP 接收程式；GNU patch 通常已刪成空檔，這行確保清掉
python3 -m py_compile pi/server.py
sudo systemctl restart race-console
curl -s http://localhost:8080/go      # 應回 0
```

已用 `python3 server.py --sim` 在 Mac 驗證：待命 `0`、倒數 `0`、倒數中停止 `0`、第 3 秒綠燈 `1`、停止 `0`、重置 `0`；燈號練習只有 `?practice=1` 會變 `1`；`/sign` 的紅燈、燈滅 GO、比賽結束三個畫面在瀏覽器確認過。綠燈判定來自 `race.tick()`，中控台的 `broadcaster` 在倒數快結束時會準時醒來，所以旗標和 LED、看板動畫同一刻翻轉。

注意：Pi 重開機後 `race.json` 若還是 `running`，旗標會直接是 `1`，要按停止或重置才會歸零；8084 的起跑模式只在旗標由 `0` 變 `1` 時起跑，不會被這種殘留的 `1` 觸發。Pi 的 IP 是 DHCP 給的，比賽前在路由器綁定固定 IP。

## 車端：一行 if

Python：

```python
from urllib.request import urlopen
if urlopen("http://192.168.0.149:8080/go", timeout=0.2).read() == b"1":
    開始()
```

Shell：

```sh
[ "$(curl -s -m 0.2 http://192.168.0.149:8080/go)" = "1" ] && 開始
```

建議只在起跑線上等待時輪詢（每 50 毫秒一次），起跑後就不要再問；timeout 要短，Wi-Fi 卡住才不會卡住控制迴圈。旗標只是通知不是保證，實體停止仍然要有。

## 本專案的 8084（cv-drive）

網頁「起跑模式」區塊：填旗標網址（預設 `http://192.168.0.149:8080/go`），照平常連接 UART、就緒後按「開啟起跑模式」。開啟後每 50 毫秒讀一次旗標，先看到 `0` 再變 `1` 就起跑並自動關閉模式（一次性，下一場再開一次）。開啟時旗標若已是 `1`（上一場沒重置）不會起跑，等它歸零。「練習訊號也算」用 `/go?practice=1`，方便用燈號練習驗流程；「旗標回 0 時停車」開啟時起跑後繼續讀旗標，變回 `0` 就停車。按「立即停車」、中斷 UART 或停止相機都會關閉起跑模式。設定存在 `cv-drive/race-start.json`（不納入同步）。程式在 `cv-drive/race_start.py`。

## 沒有中控台時的測試用旗標伺服器：`pi_race_flag.py`

只用 Python 內建功能的獨立版本，提供同樣的 `/go`、`/go?practice=1`、`/api/state` 和一個三盞燈倒數頁面（開始比賽／燈號練習／停止），可在 Mac 或 Orin 上跑來驗 8084 的起跑模式：

```sh
python3 /home/jetson/project/race-start/pi_race_flag.py --port 8090
```

網頁 `http://100.101.163.127:8090/`，8084 的旗標網址填 `http://127.0.0.1:8090/go`。
