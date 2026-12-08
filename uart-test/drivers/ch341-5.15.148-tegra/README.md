# CH340 / CH341：Orin 本次測試用驅動

目前執行中 kernel：`5.15.148-tegra`，L4T `36.4.7`。USB 已辨識到
`1a86:7523` CH340，但 USB interface 未綁定驅動、`CONFIG_USB_SERIAL_CH341`
未啟用，且系統找不到 `ch341` 模組，因此沒有 `/dev/ttyUSB*`。

此目錄只編譯缺少的 CH341 模組，使用本機已安裝的相符 headers 與
`Module.symvers`；不替換 kernel、device tree 或其他既有模組。

## 原始碼與驗證

- [NVIDIA 原始碼，固定 commit](https://gitlab.com/nvidia/nv-tegra/3rdparty/canonical/linux-jammy/-/raw/1a9075adac170fa159a97ded84cd2a482de31e8f/drivers/usb/serial/ch341.c)
- NVIDIA tag：`jetson_36.4.7`
- Commit：`1a9075adac170fa159a97ded84cd2a482de31e8f`
- 原始碼 SHA256：`f66d070eab6235b8a5c7a06a283d2feecb8fa3d81bc1323c847c2d2cbf7bd410`
- 支援已接入的 USB ID `1a86:7523`。
- `vermagic` 與系統既有 `usbserial.ko` 完全相同。
- 28 個匯入符號 CRC 與 headers 的 `Module.symvers` 一致；18 個共用匯入符號（含 `module_layout`）也與系統既有 `usbserial.ko` 一致。

詳細資訊存於 `source.json` 與 `build-verification.json`。編譯時 GCC 字串有
Ubuntu 套件修訂尾碼差異警告，但兩者均顯示 GCC 11.4.0，編譯與 MODPOST
成功。上述檢查不是實際載入或硬體往返成功的替代證據。

重建指令：

```bash
make -C /lib/modules/5.15.148-tegra/build M=/home/jetson/project/uart-test/drivers/ch341-5.15.148-tegra modules
```

## 暫時載入

這些指令需在 Orin 的互動終端執行 `sudo`；密碼不要貼入聊天。

```bash
sudo modprobe usbserial
sudo insmod /home/jetson/project/uart-test/drivers/ch341-5.15.148-tegra/ch341.ko
```

這只載入供當次開機使用，不會安裝到 `/lib/modules` 或設定永久自動載入。
若 kernel 已更新，不要強制載入此模組，應先針對新 kernel 重建並檢查。
不使用 `--force` 或略過版本檢查。

載入後查詢裝置：

```bash
cd /home/jetson/project/uart-test
python3 uart_test.py ports
```

確認實際 USB 埠名後使用它；以下 `/dev/ttyUSB0` 是範例：

```bash
python3 orin_bmduino.py check --port /dev/ttyUSB0 --count 3
python3 orin_bmduino.py check --port /dev/ttyUSB0 --count 100
```

先確認 3/3 通過，再跑 100 次。接線沿用上層韌體 README 的「Orin USB-UART
測試」：USB-TTL 的 TXD → MB D0、RXD → MB D1、共地、3.3V 訊號，轉接器
電源輸出不接；原本 HC125／Orin 排針訊號線移除。

結束所有使用此 USB 序列埠的程式後，可卸載本模組：

```bash
sudo rmmod ch341
```

此文件建立時模組已編譯與靜態檢查，尚未載入，USB-UART 硬體測試尚待執行。
