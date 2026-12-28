#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

// ============================================================================
// 板型：bread-compact-wifi-s3cam（智赞 ESP32-S3-N16R8 双 Type-C 摄像头公板）
// 外设：OV3660 摄像头 + 1.8 寸 ST7735 128x160 LCD + INMP441 麦克风 + MAX98357A 功放
//       + DRV8833 双路电机驱动（两轮差速）
// ============================================================================

// ---------------------------- 音频（I2S Simplex） ----------------------------
#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 24000

#define AUDIO_I2S_METHOD_SIMPLEX

#ifdef AUDIO_I2S_METHOD_SIMPLEX
#define AUDIO_I2S_MIC_GPIO_WS   GPIO_NUM_1
#define AUDIO_I2S_MIC_GPIO_SCK  GPIO_NUM_2
#define AUDIO_I2S_MIC_GPIO_DIN  GPIO_NUM_42
#define AUDIO_I2S_SPK_GPIO_DOUT GPIO_NUM_39
#define AUDIO_I2S_SPK_GPIO_BCLK GPIO_NUM_40
#define AUDIO_I2S_SPK_GPIO_LRCK GPIO_NUM_41
#else
#define AUDIO_I2S_GPIO_WS   GPIO_NUM_4
#define AUDIO_I2S_GPIO_BCLK GPIO_NUM_5
#define AUDIO_I2S_GPIO_DIN  GPIO_NUM_6
#define AUDIO_I2S_GPIO_DOUT GPIO_NUM_7
#endif

// ------------------------------ 按键 / 指示灯 ------------------------------
// GPIO48 已给右电机 BIN2 使用，板载 LED 不再驱动（走 Board 默认的 NoLed）
#define BUILTIN_LED_GPIO        GPIO_NUM_NC
#define BOOT_BUTTON_GPIO        GPIO_NUM_0
#define TOUCH_BUTTON_GPIO       GPIO_NUM_NC
#define VOLUME_UP_BUTTON_GPIO   GPIO_NUM_NC
#define VOLUME_DOWN_BUTTON_GPIO GPIO_NUM_NC

// ------------------------------ 摄像头 OV3660 ------------------------------
#define CAMERA_PIN_D0 GPIO_NUM_11
#define CAMERA_PIN_D1 GPIO_NUM_9
#define CAMERA_PIN_D2 GPIO_NUM_8
#define CAMERA_PIN_D3 GPIO_NUM_10
#define CAMERA_PIN_D4 GPIO_NUM_12
#define CAMERA_PIN_D5 GPIO_NUM_18
#define CAMERA_PIN_D6 GPIO_NUM_17
#define CAMERA_PIN_D7 GPIO_NUM_16
#define CAMERA_PIN_XCLK GPIO_NUM_15
#define CAMERA_PIN_PCLK GPIO_NUM_13
#define CAMERA_PIN_VSYNC GPIO_NUM_6
#define CAMERA_PIN_HREF GPIO_NUM_7
#define CAMERA_PIN_SIOC GPIO_NUM_5
#define CAMERA_PIN_SIOD GPIO_NUM_4
#define CAMERA_PIN_PWDN GPIO_NUM_NC
#define CAMERA_PIN_RESET GPIO_NUM_NC
// OV3660 标准配置：20MHz XCLK
#define XCLK_FREQ_HZ 20000000

// ------------------------- 屏幕：ST7735 128x160 (SPI) -------------------------
#define DISPLAY_BACKLIGHT_PIN GPIO_NUM_38
#define DISPLAY_MOSI_PIN      GPIO_NUM_20
#define DISPLAY_CLK_PIN       GPIO_NUM_19
#define DISPLAY_DC_PIN        GPIO_NUM_47
#define DISPLAY_RST_PIN       GPIO_NUM_21
#define DISPLAY_CS_PIN        GPIO_NUM_45

#ifdef CONFIG_LCD_ST7735_128X160
#define LCD_TYPE_ST7789_SERIAL
#define DISPLAY_WIDTH   128
#define DISPLAY_HEIGHT  160
#define DISPLAY_MIRROR_X true
#define DISPLAY_MIRROR_Y true
#define DISPLAY_SWAP_XY false
#define DISPLAY_INVERT_COLOR    false
#define DISPLAY_RGB_ORDER  LCD_RGB_ELEMENT_ORDER_RGB
// ST7735 显存 132x162，128x160 面板多出 2 列 / 1 行；不补偏移边缘就会花屏、亮线
#define DISPLAY_OFFSET_X  2
#define DISPLAY_OFFSET_Y  1
#define DISPLAY_BACKLIGHT_OUTPUT_INVERT false
#define DISPLAY_SPI_MODE 0
#endif

// ------------------------- 电机：DRV8833 双路 H 桥 -------------------------
// AIN1/AIN2 -> 左电机，BIN1/BIN2 -> 右电机
#define MOTOR_AIN1_GPIO GPIO_NUM_3
#define MOTOR_AIN2_GPIO GPIO_NUM_46
#define MOTOR_BIN1_GPIO GPIO_NUM_14
#define MOTOR_BIN2_GPIO GPIO_NUM_48

// 原厂预留的 LAMP_GPIO 与电机 BIN1(GPIO14) 冲突，本板不用
#define LAMP_GPIO GPIO_NUM_NC  // build trigger: robot eyes ui

#endif // _BOARD_CONFIG_H_

// build trigger

// rebuild trigger 2
