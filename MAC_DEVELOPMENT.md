# 在 Mac 開發自走車

主要原始碼：`/Users/Apple/MyCode/jetson-car`

部署位置：`orinnano-super:/home/jetson/project`，SSH 帳號 `jetson`。

在 Mac 的 Codex 將上述本機資料夾加入專案，並在本機專案聊天中工作。既有「自走車」遠端專案仍然指向 Orin，請使用本機專案來開發。

## 日常操作

在 Mac 終端機執行：

```sh
cd /Users/Apple/MyCode/jetson-car
python3 tools/orin-sync.py status
python3 tools/orin-sync.py push
python3 tools/orin-sync.py verify
```

- `status`：顯示準備同步的路徑、遠端修改衝突、僅存在遠端的路徑，不傳送專案檔案。
- `push`：先檢查遠端變更，再透過 SSH/rsync 同步，最後比對 SHA-256 與執行權限。只需執行這個指令就能同步並驗證。
- `verify`：確認所有納入同步的本機路徑與遠端一致。遠端獨有的檔案會列出並保留。

不需額外 Python 套件。使用 Mac 與 Orin 現有的 Python 3、SSH、rsync。SSH 使用本機既有的 `orinnano-super` 設定，遇到登入或連線問題會回報失敗，不會要求在指令裡填入密碼。

Codex 的固定開發流程已寫入 `AGENTS.md`：修改本機檔案、適當驗證、同步、確認結果。這是每次工作時執行的流程，沒有安裝背景檔案監看器。

## 斷線與衝突

Orin 斷線時仍可在 Mac 編寫與保存程式；Mac 使用 Codex 仍需能連上 Codex 服務。待 Orin 連線恢復，重新執行 `push`。rsync 會比較檔案並重試傳輸；只有最後驗證成功才代表本次同步完成。

同步不是整個專案的原子部署。中途斷線可能有部分檔案已更新，因此驗證完成前不要啟動依賴新版本的服務。

如果 Orin 上的原始碼在上次同步後被修改，工具會阻止會覆蓋該修改的傳送。先用 Git 或暫存檔保存 Mac 的修改，再把衝突路徑的遠端版本取回 Mac，讓該路徑兩邊一致，執行一次 `push` 記錄已接收的遠端版本；之後再將保存的 Mac 修改合併回來並推送。遠端刪除的路徑也需先在本機作相同處理，才能更新基準。不要重設基準檔來繞過檢查。同步期間請停止其他聊天或編輯器對同一份原始碼的修改。

每次覆寫的舊檔案會存到 Orin 的：

```text
/home/jetson/project-sync-backups/<UTC時間>-<識別碼>/
```

同步不會自動刪除 Orin 的檔案。若在 Mac 刪除或重新命名程式，舊遠端路徑會列為 remote-only；需確認用途後另行刪除，避免舊模組或啟動檔仍被使用。備份也不會自動清理。

## 同步範圍

程式碼、網頁、文件、一般素材與開發說明會同步。以下資料在首次搬移時已複製到 Mac，日常推送則保留 Orin 當下的版本：

- `usb-cam/recordings/` 錄影、`.runtime/`、`.tools/` 裝置執行環境。
- `lane-preview/settings.json` 車道與車輛參數。
- `usb-cam/focus-settings.json`、對焦暫存檔與預覽圖片。
- `wifi-setup/access.json` 暫時存取資訊。
- Python 快取、虛擬環境、環境祕密檔、日誌、PID、核心模組編譯產物。

`.git/` 與 `.orin-sync/` 只留在 Mac。來源符號連結需人工檢查，工具會拒絕同步範圍內的符號連結。

若需要取回新錄影，可在 Mac 執行：

```sh
rsync -az --partial -e 'ssh -o BatchMode=yes -o ConnectTimeout=12' \
  orinnano-super:/home/jetson/project/usb-cam/recordings/ \
  /Users/Apple/MyCode/jetson-car/usb-cam/recordings/
```

## 執行與版本管理

進入 Orin 的終端機：

```sh
ssh orinnano-super
cd /home/jetson/project
```

依各子專案 README 執行相應程式。Mac 與 Jetson 的作業系統、CUDA 和硬體環境不同，車輛、相機與 GPU 測試在 Orin 執行。同步工具本身不會啟動服務、重啟服務或操作馬達。

本機已建立 Git，第一筆紀錄保存搬移前的既有原始碼，後續紀錄保存開發流程設定；初始化紀錄以 `Codex <codex@localhost>` 標示，沒有改動全域 Git 身分或設定任何 Git 遠端。錄影、環境與即時設定已加入 `.gitignore`。完整工作目錄仍保留首次複製的環境檔案，但 Mac 不應直接使用其中的 Linux 執行檔。

首次初始化用的 `init` 已完成；正常操作不需再次執行。`.orin-sync/baseline.json` 保存上次成功同步的遠端指紋，請保留它。

同步工具的整合測試可用 `python3 tools/test_orin_sync.py` 執行；需要 Orin 連線，會在兩台機器建立獨立暫存目錄，測試傳輸、備份、排除規則、衝突與連線失敗，最後清除測試目錄，不操作自走車專案。
