# USB 攝影機錄影測試

Tailscale 網址：<http://100.101.163.127:8080>，供已連上 Tailscale 的 Mac 開啟。

1. 按「開始錄影」啟用主機 USB 攝影機。
2. 按「停止錄影」，等待轉成 H.264 MP4。
3. 播放錄影結果或從清單下載；支援播放進度拖曳。

不提供即時預覽，不錄製聲音。預設 1920×1080、要求 30 FPS；此攝影機不支援 1080p 60 FPS。實際幀率依攝影機輸出而定，影片保留拍攝時間間隔，不會強制加速至 30 FPS。

每段最長 10 分鐘。關閉頁面仍會繼續錄影，可重新開啟停止。所有內網使用者共用一個錄影工作；處理期間不能開始另一段。

不再強制套用原先的 520。拍攝前按「重新對焦並鎖定」：主機掃描手動對焦位置，以影像邊緣清晰度先粗調、再細調，固定最佳候選位置，提供單張確認照片。約需 15–40 秒，期間需保持攝影機和拍攝物體靜止；演算法可能選到背景，請務必確認目標物是否清晰再錄影。鎖定的位置存於 `focus-settings.json`，重啟及每次錄影時會重新套用。距離改變時請重新對焦；「恢復自動對焦」可切回鏡頭內建自動對焦。`--focus 數值` 可指定手動位置（本機 0–1023）。此功能使用本機既有 OpenCV。

## 檔案

影片存放於 `/home/jetson/project/usb-cam/recordings/`，不會自動刪除。失敗時保留原始 `.mkv` 或 `.partial.mp4`，可查看同名 `.log`。成功轉檔並驗證後才移除中間的 MKV。

開始時需至少 2 GB 剩餘空間，錄影期间低於 1 GB 會停止拍攝，轉檔亦需額外空間。不要在錄影或轉檔期間重啟服務；中斷後未完成檔案不會自動續作。

使用 Python 3 標準函式庫與 FFmpeg。本機 FFmpeg 與 libavdevice58 由 Ubuntu 套件解壓至 `.runtime/`，使用既有系統函式庫，未更動系統套件。`.tools/` 為建置時下載的套件暫存，不參與執行。移至其他主機時請使用相容的 FFmpeg。

## 服務

```bash
systemctl --user start usb-cam
systemctl --user stop usb-cam
systemctl --user restart usb-cam
systemctl --user status usb-cam
journalctl --user -u usb-cam -n 50
```

未設定開機自動啟動。手動啟動前先停止服務：

```bash
cd /home/jetson/project/usb-cam
python3 server.py --device /dev/video0 --width 1920 --height 1080 --fps 30
```

無登入限制，僅供可信任內網使用，不要對外轉發連接埠。提供給使用者的網址統一使用 Jetson Tailscale IP `100.101.163.127`。
