#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "esp32_camera.h"

#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/spi_common.h>

#include <driver/ledc.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define TAG "CompactWifiBoardS3Cam"

// ============================================================================
// 电机控制（DRV8833 双路 H 桥：A 路后轮驱动，B 路前轮转向电机）
//   AIN1=GPIO3  AIN2=GPIO46   AOUT1/AOUT2 -> 后轮驱动电机（一个电机带双轮）
//   BIN1=GPIO14 BIN2=GPIO48   BOUT1/BOUT2 -> 前轮转向电机（两线，靠回位弹簧自动回正）
//   每路输入一根 PWM：一根给占空比，另一根拉低 -> 正转；反过来 -> 反转
// ============================================================================
namespace {

// ESP32-S3 只有 LEDC 低速模式；背光占 LEDC_TIMER_0/CHANNEL_0，电机错开用 TIMER_1 + CH1~CH4
constexpr ledc_mode_t      kMotorMode  = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t     kMotorTimer = LEDC_TIMER_1;
constexpr ledc_timer_bit_t kMotorRes   = LEDC_TIMER_8_BIT;   // 0~255
constexpr uint32_t         kMotorFreq  = 20000;              // 20kHz，超出人耳可听范围
constexpr int              kMotorMaxDuty = 48;             // 慢速模式：最高占空比 48/255，兼顾蜗牛速度和带载扭矩
constexpr int              kMotorRampStepMs = 20;          // 变速曲线刷新间隔
constexpr int              kSteerDuty = 140;               // 转向电机占空比：够打方向又不至于猛冲
constexpr int              kSteerMaxHoldMs = 1000;         // 转向最多持续堵转时间，保护转向电机
constexpr bool             kSteerInvert = false;           // 若左右转反了，把这里改成 true（或对调 BOUT1/BOUT2）

constexpr ledc_channel_t kChDriveFwd  = LEDC_CHANNEL_1;  // AIN1
constexpr ledc_channel_t kChDriveBack = LEDC_CHANNEL_2;  // AIN2
constexpr ledc_channel_t kChSteerLeft = LEDC_CHANNEL_3;  // BIN1
constexpr ledc_channel_t kChSteerRight = LEDC_CHANNEL_4;  // BIN2

void MotorSetDuty(ledc_channel_t ch, int duty) {
    ledc_set_duty(kMotorMode, ch, duty);
    ledc_update_duty(kMotorMode, ch);
}

// 驱动电机滑行：两端断开，车靠惯性滑行
void DriveCoast() {
    MotorSetDuty(kChDriveFwd, 0);
    MotorSetDuty(kChDriveBack, 0);
}

// 驱动电机刹车：两个输入同时给满，绕组短接
void DriveBrake() {
    MotorSetDuty(kChDriveFwd, 255);
    MotorSetDuty(kChDriveBack, 255);
}

// 转向电机断电：回位弹簧把前轮拉回正中
void SteerCoast() {
    MotorSetDuty(kChSteerLeft, 0);
    MotorSetDuty(kChSteerRight, 0);
}

// dir: -1 左转，+1 右转
void SteerSet(int dir) {
    if (dir == 0) {
        SteerCoast();
        return;
    }
    if (kSteerInvert) dir = -dir;
    MotorSetDuty(kChSteerLeft,  dir < 0 ? kSteerDuty : 0);
    MotorSetDuty(kChSteerRight, dir > 0 ? kSteerDuty : 0);
}

// 后轮驱动：speed 取值 -255~255，正数前进、负数后退，统一限制到慢速占空比
void DriveSetSpeed(int speed) {
    if (speed > kMotorMaxDuty) speed = kMotorMaxDuty;
    if (speed < -kMotorMaxDuty) speed = -kMotorMaxDuty;

    MotorSetDuty(kChDriveFwd,  speed > 0 ?  speed : 0);
    MotorSetDuty(kChDriveBack, speed < 0 ? -speed : 0);
}

// 按比例缩放速度（用于缓起缓停），四舍五入并保留方向
void DriveSetSpeedScaled(int speed, float factor) {
    int s = static_cast<int>(speed * factor + (speed >= 0 ? 0.5f : -0.5f));
    DriveSetSpeed(s);
}

// 计算平滑加减速时长：前后各约 30% 时间，最长 1 秒、最短 50ms
int MotorRampMs(int duration_ms) {
    int ramp_ms = duration_ms * 3 / 10;
    if (ramp_ms > 1000) ramp_ms = 1000;
    if (ramp_ms < 50) ramp_ms = 50;
    if (ramp_ms * 2 > duration_ms) ramp_ms = duration_ms / 2;
    return ramp_ms;
}

// 慢速变速行走：开始慢 -> 中间快 -> 结束前慢下来（不负责刹车，由调用者收尾）
void DriveRamp(int speed, int duration_ms, int steer_dir = 0) {
    int ramp_ms = MotorRampMs(duration_ms);
    int steer_hold_ms = duration_ms < kSteerMaxHoldMs ? duration_ms : kSteerMaxHoldMs;
    bool steer_active = steer_dir != 0;
    if (steer_active) SteerSet(steer_dir);

    for (int elapsed = 0; elapsed < duration_ms; elapsed += kMotorRampStepMs) {
        if (steer_active && elapsed >= steer_hold_ms) {
            SteerCoast();  // 松开转向，前轮回正，避免长时间堵转
            steer_active = false;
        }
        float factor = 1.0f;
        if (elapsed < ramp_ms) {
            float u = static_cast<float>(elapsed) / static_cast<float>(ramp_ms);
            factor = u * u * (3.0f - 2.0f * u);  // smoothstep：从 0 缓慢加速到 1
        } else if (elapsed > duration_ms - ramp_ms) {
            float u = static_cast<float>(duration_ms - elapsed) / static_cast<float>(ramp_ms);
            factor = u * u * (3.0f - 2.0f * u);  // smoothstep：从 1 缓慢减速到 0
        }
        DriveSetSpeedScaled(speed, factor);
        vTaskDelay(pdMS_TO_TICKS(kMotorRampStepMs));
    }

    if (steer_active) SteerCoast();
}

// 纯前进/后退：缓起缓停，时间到自动刹车
void DriveRun(int speed, int duration_ms) {
    if (duration_ms <= 0) {
        DriveSetSpeed(speed);
        return;
    }
    DriveRamp(speed, duration_ms);
    DriveBrake();
    vTaskDelay(pdMS_TO_TICKS(100));
    DriveCoast();
}

// 像汽车一样转弯：前轮打方向 + 后轮前进，结束后前轮松开自动回正
void TurnRun(int steer_dir, int speed, int duration_ms) {
    if (duration_ms <= 0) duration_ms = 800;
    DriveRamp(speed, duration_ms, steer_dir);
    DriveBrake();
    vTaskDelay(pdMS_TO_TICKS(100));
    DriveCoast();
}

// 统一刹车：后轮刹住，前轮松开回正
void MotorStop() {
    DriveBrake();
    SteerCoast();
    vTaskDelay(pdMS_TO_TICKS(100));
    DriveCoast();
}

// 初始化：只需 ledc_timer_config + ledc_channel_config。
// 注意不能再先 gpio_config() 这 4 个脚：ESP-IDF 6.x 下 gpio_config() 会把 GPIO 保留住，
// 之后 ledc_channel_config() 会失败（日志报 "GPIO x is not usable, maybe conflict with others"），
// PWM 出不来，电机就不受控。ledc_channel_config 会自己把脚接到 LEDC，duty=0 就是低电平。
void MotorInit() {
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode = kMotorMode;
    timer_cfg.duty_resolution = kMotorRes;
    timer_cfg.timer_num = kMotorTimer;
    timer_cfg.freq_hz = kMotorFreq;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    const gpio_num_t pins[4] = {MOTOR_AIN1_GPIO, MOTOR_AIN2_GPIO, MOTOR_BIN1_GPIO, MOTOR_BIN2_GPIO};
    for (int i = 0; i < 4; ++i) {
        ledc_channel_config_t ch_cfg = {};
        ch_cfg.gpio_num = pins[i];
        ch_cfg.speed_mode = kMotorMode;
        ch_cfg.channel = static_cast<ledc_channel_t>(i + 1);
        ch_cfg.intr_type = LEDC_INTR_DISABLE;
        ch_cfg.timer_sel = kMotorTimer;
        ch_cfg.duty = 0;
        ch_cfg.hpoint = 0;
        esp_err_t err = ledc_channel_config(&ch_cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Motor: LEDC channel %d -> GPIO %d failed: %s", i + 1, pins[i], esp_err_to_name(err));
        } else {
            ESP_LOGI(TAG, "Motor: LEDC channel %d -> GPIO %d ok, duty 0", i + 1, pins[i]);
        }
    }
    DriveCoast();
    SteerCoast();
}

void MotorRegisterTools() {
    auto& mcp = McpServer::GetInstance();

    mcp.AddTool("self.motor.forward",
        "让机器人慢速向前走（已限制为慢速，起步和停车会自动缓起缓停，前轮自动回正）。speed 是速度 0-120，duration_ms 是走多少毫秒，时间到自动停。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 80, 0, 120),
            Property("duration_ms", kPropertyTypeInteger, 1500, 0, 10000),
        }),
        [](const PropertyList& p) -> ToolResult {
            int speed = p["speed"].value<int>();
            int ms = p["duration_ms"].value<int>();
            DriveRun(speed, ms);
            return true;
        });

    mcp.AddTool("self.motor.backward",
        "让机器人慢速向后退（已限制为慢速，起步和停车会自动缓起缓停，前轮自动回正）。speed 是速度 0-120，duration_ms 是退多少毫秒，时间到自动停。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 80, 0, 120),
            Property("duration_ms", kPropertyTypeInteger, 1500, 0, 10000),
        }),
        [](const PropertyList& p) -> ToolResult {
            int speed = p["speed"].value<int>();
            int ms = p["duration_ms"].value<int>();
            DriveRun(-speed, ms);
            return true;
        });

    mcp.AddTool("self.motor.turn_left",
        "让机器人像汽车一样向左转弯（不是原地转）：前轮向左打，同时后轮慢速前进，转完前轮自动回正。speed 是前进速度 0-120，duration_ms 是转弯持续多少毫秒，建议 400-1000。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 80, 0, 120),
            Property("duration_ms", kPropertyTypeInteger, 700, 100, 3000),
        }),
        [](const PropertyList& p) -> ToolResult {
            int speed = p["speed"].value<int>();
            int ms = p["duration_ms"].value<int>();
            TurnRun(-1, speed, ms);
            return true;
        });

    mcp.AddTool("self.motor.turn_right",
        "让机器人像汽车一样向右转弯（不是原地转）：前轮向右打，同时后轮慢速前进，转完前轮自动回正。speed 是前进速度 0-120，duration_ms 是转弯持续多少毫秒，建议 400-1000。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 80, 0, 120),
            Property("duration_ms", kPropertyTypeInteger, 700, 100, 3000),
        }),
        [](const PropertyList& p) -> ToolResult {
            int speed = p["speed"].value<int>();
            int ms = p["duration_ms"].value<int>();
            TurnRun(1, speed, ms);
            return true;
        });

    mcp.AddTool("self.motor.stop",
        "让机器人立刻停下，前轮松开自动回正。用户说停、别动、刹车时调用。",
        PropertyList(),
        [](const PropertyList&) -> ToolResult {
            MotorStop();
            return true;
        });
}

}  // namespace

class CompactWifiBoardS3Cam : public WifiBoard {
private:
    Button boot_button_;
#ifndef CONFIG_BREAD_COMPACT_WIFI_CAM_DISABLE_LCD
    LcdDisplay* display_ = nullptr;
#endif
    Esp32Camera* camera_ = nullptr;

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
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 20 * 1000 * 1000;  // ST7735 上限只有十几兆，40MHz 必花屏
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
        // ST7735 走 ST7789 通用驱动（兼容）
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));

        esp_lcd_panel_reset(panel);
        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);

        display_ = new SpiLcdDisplay(panel_io, panel,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                    DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y,
                                    DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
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
    CompactWifiBoardS3Cam() : boot_button_(BOOT_BUTTON_GPIO) {
        MotorInit();  // 最先接管 4 个电机脚（LEDC 输出，duty 0 = 低电平），避免上电飞转
#ifndef CONFIG_BREAD_COMPACT_WIFI_CAM_DISABLE_LCD
        InitializeSpi();
        InitializeLcdDisplay();
#endif
        InitializeButtons();
        InitializeCamera();
        MotorRegisterTools();
#ifndef CONFIG_BREAD_COMPACT_WIFI_CAM_DISABLE_LCD
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            GetBacklight()->RestoreBrightness();
        }
#endif
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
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
