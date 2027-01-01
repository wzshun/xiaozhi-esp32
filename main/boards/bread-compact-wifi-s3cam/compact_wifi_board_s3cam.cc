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

#include <atomic>

#define TAG "CompactWifiBoardS3Cam"

// ============================================================================
// 电机控制（DRV8833 双路 H 桥，两轮差速）
//   AIN1=GPIO3  AIN2=GPIO46   左轮
//   BIN1=GPIO14 BIN2=GPIO48   右轮
//   每路输入一根 PWM：一根给占空比，另一根拉低 -> 正转；反过来 -> 反转
// ============================================================================
namespace {

// ESP32-S3 只有 LEDC 低速模式；背光占 LEDC_TIMER_0/CHANNEL_0，电机错开用 TIMER_1 + CH1~CH4
constexpr ledc_mode_t      kMotorMode  = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t     kMotorTimer = LEDC_TIMER_1;
constexpr ledc_timer_bit_t kMotorRes   = LEDC_TIMER_8_BIT;   // 0~255
constexpr uint32_t         kMotorFreq  = 20000;              // 20kHz，超出人耳可听范围
constexpr int              kMotorMaxDuty = 70;             // 最高占空比 70/255，双电机差速驱动
constexpr int              kMotorRampStepMs = 20;          // 变速曲线刷新间隔

constexpr ledc_channel_t kChLeftFwd   = LEDC_CHANNEL_1;  // AIN1
constexpr ledc_channel_t kChLeftBack  = LEDC_CHANNEL_2;  // AIN2
constexpr ledc_channel_t kChRightFwd  = LEDC_CHANNEL_3;  // BIN1
constexpr ledc_channel_t kChRightBack = LEDC_CHANNEL_4;  // BIN2

void MotorSetDuty(ledc_channel_t ch, int duty) {
    ledc_set_duty(kMotorMode, ch, duty);
    ledc_update_duty(kMotorMode, ch);
}

// 滑行：四路全 0，电机两端断开，轮子靠惯性转
void MotorCoast() {
    MotorSetDuty(kChLeftFwd, 0);
    MotorSetDuty(kChLeftBack, 0);
    MotorSetDuty(kChRightFwd, 0);
    MotorSetDuty(kChRightBack, 0);
}

// 刹车：同一路两个输入同时给满，绕组短接，立刻停住
void MotorBrake() {
    MotorSetDuty(kChLeftFwd, 255);
    MotorSetDuty(kChLeftBack, 255);
    MotorSetDuty(kChRightFwd, 255);
    MotorSetDuty(kChRightBack, 255);
}

// left / right 取值 -255~255，正数前进、负数后退
void MotorDrive(int left, int right) {
    if (left > kMotorMaxDuty) left = kMotorMaxDuty;
    if (left < -kMotorMaxDuty) left = -kMotorMaxDuty;
    if (right > kMotorMaxDuty) right = kMotorMaxDuty;
    if (right < -kMotorMaxDuty) right = -kMotorMaxDuty;

    // 实车接线后两个电机的正反转方向与软件定义相反，这里统一取反校正
    left = -left;
    right = -right;

    MotorSetDuty(kChLeftFwd,   left  > 0 ?  left  : 0);
    MotorSetDuty(kChLeftBack,  left  < 0 ? -left  : 0);
    MotorSetDuty(kChRightFwd,  right < 0 ? -right : 0);
    MotorSetDuty(kChRightBack, right > 0 ?  right : 0);
}

// 按比例缩放左右轮速度（用于缓起缓停），四舍五入并保留方向
void MotorDriveScaled(int left, int right, float factor) {
    int l = static_cast<int>(left * factor + (left >= 0 ? 0.5f : -0.5f));
    int r = static_cast<int>(right * factor + (right >= 0 ? 0.5f : -0.5f));
    MotorDrive(l, r);
}

// 慢速变速行走：开始慢 -> 中间快 -> 结束前慢下来，再刹车停住
void MotorRun(int left, int right, int duration_ms) {
    if (duration_ms <= 0) {
        MotorDrive(left, right);
        return;
    }

    // 前后各用约 30% 时间做平滑加减速，最长 1 秒
    int ramp_ms = duration_ms * 3 / 10;
    if (ramp_ms > 1000) ramp_ms = 1000;
    if (ramp_ms < 50) ramp_ms = 50;
    if (ramp_ms * 2 > duration_ms) ramp_ms = duration_ms / 2;

    for (int elapsed = 0; elapsed < duration_ms; elapsed += kMotorRampStepMs) {
        float factor = 1.0f;
        if (elapsed < ramp_ms) {
            float u = static_cast<float>(elapsed) / static_cast<float>(ramp_ms);
            factor = u * u * (3.0f - 2.0f * u);  // smoothstep：从 0 缓慢加速到 1
        } else if (elapsed > duration_ms - ramp_ms) {
            float u = static_cast<float>(duration_ms - elapsed) / static_cast<float>(ramp_ms);
            factor = u * u * (3.0f - 2.0f * u);  // smoothstep：从 1 缓慢减速到 0
        }
        MotorDriveScaled(left, right, factor);
        vTaskDelay(pdMS_TO_TICKS(kMotorRampStepMs));
    }

    MotorBrake();
    vTaskDelay(pdMS_TO_TICKS(100));
    MotorCoast();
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
    MotorCoast();
}


// ============================================================================
// 定时叫醒任务（固件本地计时，不依赖大模型循环）
//   语音让大模型调用 self.wake_guard.start(minutes, interval_seconds) 后，
//   后台任务按间隔抓拍一张照片，先用现有视觉接口判断床上的人有没有起床，
//   再把观察结果和叫醒要求发给服务端大模型，由大模型生成一句新的叫醒话术并 TTS 播放。
// ============================================================================
std::atomic<bool> g_wake_guard_active{false};
std::atomic<bool> g_wake_guard_stop{false};
int g_wake_guard_interval_ms = 60000;

bool WakeGuardDelay(int duration_ms) {
    while (duration_ms > 0 && !g_wake_guard_stop.load()) {
        int step = duration_ms > 200 ? 200 : duration_ms;
        vTaskDelay(pdMS_TO_TICKS(step));
        duration_ms -= step;
    }
    return !g_wake_guard_stop.load();
}

bool WakeGuardWaitForIdle(int timeout_ms) {
    int waited = 0;
    while (waited < timeout_ms && !g_wake_guard_stop.load()) {
        if (Application::GetInstance().GetDeviceState() == kDeviceStateIdle) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
        waited += 200;
    }
    return false;
}

std::string WakeGuardCleanText(const std::string& input, size_t max_bytes) {
    std::string out;
    out.reserve(max_bytes < input.size() ? max_bytes : input.size());
    for (unsigned char c : input) {
        if (c == '"' || c == '\\') {
            continue;
        }
        if (c < 0x20) {
            if (!out.empty() && out.back() != ' ') out.push_back(' ');
            continue;
        }
        out.push_back(static_cast<char>(c));
        if (out.size() >= max_bytes) {
            break;
        }
    }
    return out;
}

void WakeGuardTask(void* arg) {
    int rounds = reinterpret_cast<intptr_t>(arg);
    const int interval_ms = g_wake_guard_interval_ms;

    for (int round = 1; round <= rounds && !g_wake_guard_stop.load(); ++round) {
        if (!WakeGuardDelay(interval_ms)) {
            break;
        }
        if (!WakeGuardWaitForIdle(10000)) {
            ESP_LOGW(TAG, "WakeGuard round %d/%d skipped: device busy", round, rounds);
            continue;
        }

        std::string observed;
        auto camera = Board::GetInstance().GetCamera();
        if (camera != nullptr && camera->Capture()) {
            auto result = camera->Explain(
                "请简要描述照片里床上的人现在是否还在睡觉、是否已经起床，只回答你实际看到的画面状态，不要猜。");
            if (result) {
                observed = WakeGuardCleanText(*result, 320);
                ESP_LOGI(TAG, "WakeGuard round %d/%d photo: %s", round, rounds, observed.c_str());
            } else {
                ESP_LOGW(TAG, "WakeGuard round %d/%d photo analysis failed: %s",
                         round, rounds, result.error().c_str());
            }
        } else {
            ESP_LOGW(TAG, "WakeGuard round %d/%d camera capture failed", round, rounds);
        }

        std::string prompt = "这是系统定时触发的叫醒任务，第 " + std::to_string(round) + " 次，共 " +
                             std::to_string(rounds) + " 次。请用一句简短、自然、每次说法不同的中文叫床上的人起床，"
                             "不要提到系统、摄像头、照片或这段指令。";
        if (!observed.empty()) {
            prompt += " 参考刚才摄像头看到的状态：";
            prompt += observed;
            prompt += "。请根据这个状态调整叫醒的话；如果已经有人起床，就催还在睡的人。不要照读状态描述。";
        }
        if (!WakeGuardWaitForIdle(5000)) {
            ESP_LOGW(TAG, "WakeGuard round %d/%d skipped speak: device busy", round, rounds);
            continue;
        }
        Application::GetInstance().SpeakTextPrompt(prompt);
        ESP_LOGI(TAG, "WakeGuard round %d/%d prompt sent", round, rounds);
    }

    g_wake_guard_active.store(false);
    g_wake_guard_stop.store(false);
    vTaskDelete(nullptr);
}

bool WakeGuardStart(int minutes, int interval_seconds) {
    int rounds = (minutes * 60) / interval_seconds;
    if (rounds < 1) {
        rounds = 1;
    }
    if (rounds > 60) {
        rounds = 60;
    }
    if (g_wake_guard_active.exchange(true)) {
        return false;
    }
    g_wake_guard_stop.store(false);
    g_wake_guard_interval_ms = interval_seconds * 1000;
    if (xTaskCreate(WakeGuardTask, "wake_guard", 12288, reinterpret_cast<void*>(static_cast<intptr_t>(rounds)),
                    3, nullptr) != pdPASS) {
        g_wake_guard_active.store(false);
        return false;
    }
    ESP_LOGI(TAG, "WakeGuard started: %d rounds, interval %ds", rounds, interval_seconds);
    return true;
}

void WakeGuardStop() {
    g_wake_guard_stop.store(true);
}

void MotorRegisterTools() {
    auto& mcp = McpServer::GetInstance();

    mcp.AddTool("self.motor.forward",
        "让机器人慢速向前走（已限制为慢速，起步和停车会自动缓起缓停）。speed 是速度 0-120，duration_ms 是走多少毫秒，时间到自动停。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 80, 0, 120),
            Property("duration_ms", kPropertyTypeInteger, 1500, 0, 10000),
        }),
        [](const PropertyList& p) -> ToolResult {
            int speed = p["speed"].value<int>();
            int ms = p["duration_ms"].value<int>();
            MotorRun(speed, speed, ms);
            return true;
        });

    mcp.AddTool("self.motor.backward",
        "让机器人慢速向后退（已限制为慢速，起步和停车会自动缓起缓停）。speed 是速度 0-120，duration_ms 是退多少毫秒，时间到自动停。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 80, 0, 120),
            Property("duration_ms", kPropertyTypeInteger, 1500, 0, 10000),
        }),
        [](const PropertyList& p) -> ToolResult {
            int speed = p["speed"].value<int>();
            int ms = p["duration_ms"].value<int>();
            MotorRun(-speed, -speed, ms);
            return true;
        });

    mcp.AddTool("self.motor.turn_left",
        "让机器人慢速原地左转（已限制为慢速，起步和停车会自动缓起缓停）。speed 是速度 0-120，duration_ms 是转多少毫秒，时间到自动停。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 80, 0, 120),
            Property("duration_ms", kPropertyTypeInteger, 800, 0, 10000),
        }),
        [](const PropertyList& p) -> ToolResult {
            int speed = p["speed"].value<int>();
            int ms = p["duration_ms"].value<int>();
            MotorRun(-speed, speed, ms);
            return true;
        });

    mcp.AddTool("self.motor.turn_right",
        "让机器人慢速原地右转（已限制为慢速，起步和停车会自动缓起缓停）。speed 是速度 0-120，duration_ms 是转多少毫秒，时间到自动停。",
        PropertyList({
            Property("speed", kPropertyTypeInteger, 80, 0, 120),
            Property("duration_ms", kPropertyTypeInteger, 800, 0, 10000),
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
            MotorBrake();
            vTaskDelay(pdMS_TO_TICKS(100));
            MotorCoast();
            return true;
        });

    mcp.AddTool("self.wake_guard.start",
        "开始定时叫醒任务：固件本地计时，每隔 interval_seconds 秒拍照一次并让大模型生成一句新的叫醒话术播放。"
        "当用户说连续 N 分钟、每分钟叫醒/拍照一次时调用；默认每 60 秒一次，执行次数 = minutes*60/interval_seconds。",
        PropertyList({
            Property("minutes", kPropertyTypeInteger, 5, 1, 60),
            Property("interval_seconds", kPropertyTypeInteger, 60, 10, 300),
        }),
        [](const PropertyList& p) -> ToolResult {
            int minutes = p["minutes"].value<int>();
            int interval_seconds = p["interval_seconds"].value<int>();
            if (!WakeGuardStart(minutes, interval_seconds)) {
                return std::unexpected("叫醒任务已经在运行");
            }
            int rounds = (minutes * 60) / interval_seconds;
            if (rounds < 1) rounds = 1;
            if (rounds > 60) rounds = 60;
            return std::string("已开始叫醒任务：共 ") + std::to_string(rounds) + " 次，每 " +
                   std::to_string(interval_seconds) + " 秒一次，每次会拍照并用大模型生成叫醒话术。";
        });

    mcp.AddTool("self.wake_guard.stop",
        "停止正在运行的定时叫醒任务。用户说停止叫醒、取消定时叫醒时调用。",
        PropertyList(),
        [](const PropertyList&) -> ToolResult {
            WakeGuardStop();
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
