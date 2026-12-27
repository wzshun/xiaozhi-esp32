#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "esp32_camera.h"

#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/spi_common.h>

#if defined(LCD_TYPE_ILI9341_SERIAL)
#include "esp_lcd_ili9341.h"
#endif

#if defined(LCD_TYPE_GC9A01_SERIAL)
#include "esp_lcd_gc9a01.h"
static const gc9a01_lcd_init_cmd_t gc9107_lcd_init_cmds[] = {
    //  {cmd, { data }, data_size, delay_ms}
    {0xfe, (uint8_t[]){0x00}, 0, 0},
    {0xef, (uint8_t[]){0x00}, 0, 0},
    {0xb0, (uint8_t[]){0xc0}, 1, 0},
    {0xb1, (uint8_t[]){0x80}, 1, 0},
    {0xb2, (uint8_t[]){0x27}, 1, 0},
    {0xb3, (uint8_t[]){0x13}, 1, 0},
    {0xb6, (uint8_t[]){0x19}, 1, 0},
    {0xb7, (uint8_t[]){0x05}, 1, 0},
    {0xac, (uint8_t[]){0xc8}, 1, 0},
    {0xab, (uint8_t[]){0x0f}, 1, 0},
    {0x3a, (uint8_t[]){0x05}, 1, 0},
    {0xb4, (uint8_t[]){0x04}, 1, 0},
    {0xa8, (uint8_t[]){0x08}, 1, 0},
    {0xb8, (uint8_t[]){0x08}, 1, 0},
    {0xea, (uint8_t[]){0x02}, 1, 0},
    {0xe8, (uint8_t[]){0x2A}, 1, 0},
    {0xe9, (uint8_t[]){0x47}, 1, 0},
    {0xe7, (uint8_t[]){0x5f}, 1, 0},
    {0xc6, (uint8_t[]){0x21}, 1, 0},
    {0xc7, (uint8_t[]){0x15}, 1, 0},
    {0xf0,
    (uint8_t[]){0x1D, 0x38, 0x09, 0x4D, 0x92, 0x2F, 0x35, 0x52, 0x1E, 0x0C,
                0x04, 0x12, 0x14, 0x1f},
    14, 0},
    {0xf1,
    (uint8_t[]){0x16, 0x40, 0x1C, 0x54, 0xA9, 0x2D, 0x2E, 0x56, 0x10, 0x0D,
                0x0C, 0x1A, 0x14, 0x1E},
    14, 0},
    {0xf4, (uint8_t[]){0x00, 0x00, 0xFF}, 3, 0},
    {0xba, (uint8_t[]){0xFF, 0xFF}, 2, 0},
};
#endif
 
/* ================= 电机控制（DRV8833）开始 ================= */
#include <driver/ledc.h>
#include <esp_timer.h>

namespace {

constexpr gpio_num_t MOTOR_AIN1 = GPIO_NUM_3;
constexpr gpio_num_t MOTOR_AIN2 = GPIO_NUM_46;
constexpr gpio_num_t MOTOR_BIN1 = GPIO_NUM_14;
constexpr gpio_num_t MOTOR_BIN2 = GPIO_NUM_48;

constexpr ledc_mode_t      MOTOR_MODE  = LEDC_HIGH_SPEED_MODE;
constexpr ledc_timer_t     MOTOR_TIMER = LEDC_TIMER_0;
constexpr ledc_timer_bit_t MOTOR_RES   = LEDC_TIMER_8_BIT;
constexpr uint32_t         MOTOR_FREQ  = 20000;

// 哪个轮子转向反了，就把对应的 1 改成 -1
constexpr int MOTOR_DIR_LEFT  = 1;
constexpr int MOTOR_DIR_RIGHT = 1;

esp_timer_handle_t motor_stop_timer = nullptr;

void MotorSetDuty(ledc_channel_t ch, int duty) {
    ledc_set_duty(MOTOR_MODE, ch, duty);
    ledc_update_duty(MOTOR_MODE, ch);
}

void MotorCoast() {
    MotorSetDuty(LEDC_CHANNEL_0, 0);
    MotorSetDuty(LEDC_CHANNEL_1, 0);
    MotorSetDuty(LEDC_CHANNEL_2, 0);
    MotorSetDuty(LEDC_CHANNEL_3, 0);
}

void MotorDrive(int left, int right) {
    left  = left  * MOTOR_DIR_LEFT;
    right = right * MOTOR_DIR_RIGHT;
    MotorSetDuty(LEDC_CHANNEL_0, left  > 0 ?  left : 0);
    MotorSetDuty(LEDC_CHANNEL_1, left  < 0 ? -left : 0);
    MotorSetDuty(LEDC_CHANNEL_2, right > 0 ?  right : 0);
    MotorSetDuty(LEDC_CHANNEL_3, right < 0 ? -right : 0);
}

void MotorRun(int left, int right, int duration_ms) {
    if (motor_stop_timer != nullptr) {
        esp_timer_stop(motor_stop_timer);
    }
    MotorDrive(left, right);
    if (duration_ms > 0 && motor_stop_timer != nullptr) {
        esp_timer_start_once(motor_stop_timer, (uint64_t)duration_ms * 1000);
    }
}

void MotorInit() {
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode = MOTOR_MODE;
    timer_cfg.duty_resolution = MOTOR_RES;
    timer_cfg.timer_num = MOTOR_TIMER;
    timer_cfg.freq_hz = MOTOR_FREQ;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    const gpio_num_t pins[4] = {MOTOR_AIN1, MOTOR_AIN2, MOTOR_BIN1, MOTOR_BIN2};
    for (int i = 0; i < 4; ++i) {
        ledc_channel_config_t ch_cfg = {};
        ch_cfg.gpio_num = pins[i];
        ch_cfg.speed_mode = MOTOR_MODE;
        ch_cfg.channel = static_cast<ledc_channel_t>(i);
        ch_cfg.intr_type = LEDC_INTR_DISABLE;
        ch_cfg.timer_sel = MOTOR_TIMER;
        ch_cfg.duty = 0;
        ch_cfg.hpoint = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
    }
    MotorCoast();

    esp_timer_create_args_t args = {};
    args.callback = [](void*) { MotorCoast(); };
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "motor_stop";
    args.skip_unhandled_events = true;
    ESP_ERROR_CHECK(esp_timer_create(&args, &motor_stop_timer));
}

void MotorRegisterTools() {
    auto& mcp = McpServer::GetInstance();

    mcp.AddTool("self.motor.forward",
        "让机器人向前走。speed 是速度 0-255，duration_ms 是持续多少毫秒，时间到自动停。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 150, 0, 255),
            Property("duration_ms", kPropertyTypeInteger, 1500, 0, 10000),
        }),
        [](const PropertyList& p) -> ToolResult {
            int speed = p["speed"].value<int>();
            int ms = p["duration_ms"].value<int>();
            MotorRun(speed, speed, ms);
            return true;
        });

    mcp.AddTool("self.motor.backward",
        "让机器人向后退。speed 是速度 0-255，duration_ms 是持续多少毫秒，时间到自动停。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 150, 0, 255),
            Property("duration_ms", kPropertyTypeInteger, 1500, 0, 10000),
        }),
        [](const PropertyList& p) -> ToolResult {
            int speed = p["speed"].value<int>();
            int ms = p["duration_ms"].value<int>();
            MotorRun(-speed, -speed, ms);
            return true;
        });

    mcp.AddTool("self.motor.turn_left",
        "让机器人原地左转。speed 是速度 0-255，duration_ms 是持续多少毫秒，时间到自动停。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 150, 0, 255),
            Property("duration_ms", kPropertyTypeInteger, 1000, 0, 10000),
        }),
        [](const PropertyList& p) -> ToolResult {
            int speed = p["speed"].value<int>();
            int ms = p["duration_ms"].value<int>();
            MotorRun(-speed, speed, ms);
            return true;
        });

    mcp.AddTool("self.motor.turn_right",
        "让机器人原地右转。speed 是速度 0-255，duration_ms 是持续多少毫秒，时间到自动停。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 150, 0, 255),
            Property("duration_ms", kPropertyTypeInteger, 1000, 0, 10000),
        }),
        [](const PropertyList& p) -> ToolResult {
            int speed = p["speed"].value<int>();
            int ms = p["duration_ms"].value<int>();
            MotorRun(speed, -speed, ms);
            return true;
        });

    mcp.AddTool("self.motor.stop",
        "让机器人立刻停下。用户说停、别动、刹车时调用。",
        PropertyList(),
        [](const PropertyList&) -> ToolResult {
            if (motor_stop_timer != nullptr) {
                esp_timer_stop(motor_stop_timer);
            }
            MotorCoast();
            return true;
        });
}

}  // namespace
/* ================= 电机控制结束 ================= */
#define TAG "CompactWifiBoardS3Cam"

class CompactWifiBoardS3Cam : public WifiBoard {
private:
 
    Button boot_button_;
#ifndef CONFIG_BREAD_COMPACT_WIFI_CAM_DISABLE_LCD
    LcdDisplay* display_;
#endif
    Esp32Camera* camera_;

#ifndef CONFIG_BREAD_COMPACT_WIFI_CAM_DISABLE_LCD
    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        // 液晶屏控制IO初始化
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        // 初始化液晶屏驱动芯片
        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
#if defined(LCD_TYPE_ILI9341_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(panel_io, &panel_config, &panel));
#elif defined(LCD_TYPE_GC9A01_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(panel_io, &panel_config, &panel));
        gc9a01_vendor_config_t gc9107_vendor_config = {
            .init_cmds = gc9107_lcd_init_cmds,
            .init_cmds_size = sizeof(gc9107_lcd_init_cmds) / sizeof(gc9a01_lcd_init_cmd_t),
        };        
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
#endif
        
        esp_lcd_panel_reset(panel);

        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
#ifdef  LCD_TYPE_GC9A01_SERIAL
        panel_config.vendor_config = &gc9107_vendor_config;
#endif
        display_ = new SpiLcdDisplay(panel_io, panel,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

#endif

    void InitializeCamera() {
        camera_config_t config = {};
        config.pin_d0 = CAMERA_PIN_D0;
        config.pin_d1 = CAMERA_PIN_D1;
        config.pin_d2 = CAMERA_PIN_D2;
        config.pin_d3 = CAMERA_PIN_D3;
        config.pin_d4 = CAMERA_PIN_D4;
        config.pin_d5 = CAMERA_PIN_D5;
        config.pin_d6 = CAMERA_PIN_D6;
        config.pin_d7 = CAMERA_PIN_D7;
        config.pin_xclk = CAMERA_PIN_XCLK;
        config.pin_pclk = CAMERA_PIN_PCLK;
        config.pin_vsync = CAMERA_PIN_VSYNC;
        config.pin_href = CAMERA_PIN_HREF;
        config.pin_sccb_sda = CAMERA_PIN_SIOD;
        config.pin_sccb_scl = CAMERA_PIN_SIOC;
        config.sccb_i2c_port = 0;
        config.pin_pwdn = CAMERA_PIN_PWDN;
        config.pin_reset = CAMERA_PIN_RESET;
        config.xclk_freq_hz = XCLK_FREQ_HZ;
        config.pixel_format = PIXFORMAT_RGB565;
        config.frame_size = FRAMESIZE_VGA;
        config.jpeg_quality = 12;
        config.fb_count = 1;
        config.fb_location = CAMERA_FB_IN_PSRAM;
        config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
        camera_ = new Esp32Camera(config);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

public:
    CompactWifiBoardS3Cam() :
        boot_button_(BOOT_BUTTON_GPIO) {
#ifndef CONFIG_BREAD_COMPACT_WIFI_CAM_DISABLE_LCD
        InitializeSpi();
        InitializeLcdDisplay();
#endif
        InitializeButtons();
        InitializeCamera();
        MotorInit();
        MotorRegisterTools();
#ifndef CONFIG_BREAD_COMPACT_WIFI_CAM_DISABLE_LCD
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            GetBacklight()->RestoreBrightness();
        }
#endif

    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

#ifndef CONFIG_BREAD_COMPACT_WIFI_CAM_DISABLE_LCD
    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
            return &backlight;
        }
        return nullptr;
    }
#endif

    virtual Camera* GetCamera() override {
        return camera_;
    }
};

DECLARE_BOARD(CompactWifiBoardS3Cam);
