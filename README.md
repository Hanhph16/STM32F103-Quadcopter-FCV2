# Sơ đồ chân FCV2 (STM32F103C8T6)

| Chân MCU | Kết nối |
|---|---|
| `PA0` | Receiver (RX) — PPM |
| `PB6` | ESC Motor M3 (Sau-Phải, CW) + 5V BEC |
| `PB7` | ESC Motor M4 (Sau-Trái, CCW) |
| `PB8` | ESC Motor M1 (Trước-Trái, CW) |
| `PB9` | ESC Motor M2 (Trước-Phải, CCW) |
| `PB10` | I2C SCL — MPU-6050, MS5611, OLED SSD1306, La bàn GY-271 |
| `PB11` | I2C SDA — MPU-6050, MS5611, OLED SSD1306, La bàn GY-271 |
| `PA9` | ESP32-CAM U0R (GPIO3) |
| `PA10` | GPS GY-NEO6MV2 TX |
| `PA2` | GPS GY-NEO6MV2 RX |
| `PA13` | ST-Link V2 SWDIO |
| `PA14` | ST-Link V2 SWCLK |
| `PC13` | LED trạng thái (onboard) |
| `PB12` | Debug loop (`DBG_LOOP`) |
| `PD0 / PD1` | Thạch anh ngoài 8 MHz |
