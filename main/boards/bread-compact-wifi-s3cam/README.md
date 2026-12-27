# bread-compact-wifi-s3cam（智赞 ESP32-S3-N16R8 摄像头公板）

ESP32-S3-N16R8 + OV3660 摄像头 + 1.8 寸 ST7735 128x160 LCD + INMP441 麦克风 + MAX98357A 功放 + DRV8833 双路电机驱动。

## 引脚

| 模块 | 引脚 |
|---|---|
| ST7735 背光 | GPIO38 |
| ST7735 MOSI / CLK / DC / RST / CS | GPIO20 / 19 / 47 / 21 / 45 |
| OV3660 D0~D7 | 11 / 9 / 8 / 10 / 12 / 18 / 17 / 16 |
| OV3660 XCLK / PCLK / VSYNC / HREF | 15 / 13 / 6 / 7 |
| OV3660 SIOC / SIOD | 5 / 4 |
| 麦克风 WS / SCK / DIN | 1 / 2 / 42 |
| 功放 DOUT / BCLK / LRCK | 39 / 40 / 41 |
| DRV8833 AIN1 / AIN2（左轮） | GPIO3 / GPIO46 |
| DRV8833 BIN1 / BIN2（右轮） | GPIO14 / GPIO48 |
| 按键 BOOT | GPIO0 |

GPIO48 已给右电机 BIN2，板载 LED 不再使用。

## 关键配置

- 屏幕：ST7735 128x160，SPI 20MHz，偏移 X+2 / Y+1
- 摄像头：OV3660，XCLK 10MHz，QVGA RGB565
- 电机：LEDC 低速模式，TIMER_1，8bit，20kHz，CH1~CH4

## 编译

```bash
python scripts/build.py bread-compact-wifi-s3cam --language zh-CN
```

`config.json` 里已带 `CONFIG_LCD_ST7735_128X160=y` 和 `CONFIG_CAMERA_OV3660=y`。
