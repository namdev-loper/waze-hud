# Waze HUD — ESP32-C3 + ST7789 240×240

Firmware HUD hiển thị dữ liệu điều hướng Waze trên màn hình LCD, nhận dữ liệu
qua Bluetooth Low Energy bằng giao thức **HLP/1** (JSON per line).

Bản port này chuyển firmware gốc ESP-IDF sang **Arduino / PlatformIO** để dễ
build và nạp trên board `esp32-c3-devkitm-1`.

- Firmware gốc (ESP-IDF): https://github.com/quangdo92/waze-hud
- Tài liệu giao thức HLP: xem `waze-hud-link-sdk-ai-bundle.md` trong repo gốc

## Phần cứng

| Thành phần | Chi tiết |
|---|---|
| MCU | ESP32-C3 (DevKitM-1) |
| Màn hình | ST7789 240×240, SPI |
| Giao tiếp app | BLE GATT service `8a7e0001-4d6e-4c48-9a9d-484c504c0001` |

### Sơ đồ chân LCD

| Tín hiệu | GPIO |
|---|---|
| SCLK | 4 |
| MOSI | 6 |
| DC   | 2 |
| RST  | 10 |
| CS   | không dùng (-1) |
| BL   | không dùng (-1) |

Nút chức năng: GPIO9 (nhấn = xoay 180°, nhấn đúp = mirror, giữ = system status).

## Đặc điểm panel

- Panel dùng **inverted source polarity**: cần lệnh `INVON` để nền đen hiển
  thị đúng (`TFT_INVERSION_ON` trong `platformio.ini`, `setInvertColor` áp
  dụng `!invert`).
- `setSwapBytes(true)` để đổi endianness RGB565 trên SPI.
- BLE advertising: tên `WazeHUD` + service UUID trong adv packet chính,
  không dùng scan response (app Android lọc theo service UUID).

## Build & nạp

```bash
pio run -t upload
pio device monitor -b 115200
```

`WAZE_HUD_MOCK_MODE=0` trong `platformio.ini` — firmware chạy BLE/HLP thật.
Đổi thành `1` để chạy mock scenario không cần điện thoại.

## Giao thức HLP/1

- **TX** (`...0002`): Android → thiết bị, write with response
- **RX** (`...0003`): thiết bị → Android, notify (CCCD `0x2902`)
- **Capabilities** (`...0004`): read, JSON `{"v":1,"caps":{"transport":"ble","maxFrame":512}}`
- Thiết bị gửi `dev` declaration ngay sau khi Android bật notification,
  yêu cầu rate 4 Hz.
