// 万能定时监控（修复版）+ 局域网摄像头网页抓拍
// 单独放在板级目录里由 CMake glob 自动编译，避免改动较大的板级主文件。

#include "application.h"
#include "board.h"
#include "esp32_camera.h"
#include "mcp_server.h"
#include "wifi_manager.h"

#include <esp_http_server.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <atomic>
#include <cstdio>
#include <mutex>
#include <string>
#include <vector>

#define TAG "CamWebMonitor"

namespace {

// ============================================================================
// 万能定时监控任务
// ============================================================================
std::atomic<bool> g_monitor_active{false};
std::atomic<bool> g_monitor_stop{false};
std::atomic<int> g_monitor_rounds_done{0};
int g_monitor_interval_ms = 60000;
std::mutex g_monitor_mutex;
std::mutex g_camera_lock;
std::string g_monitor_task_text;
std::string g_monitor_last_observed;
std::string g_monitor_history;
constexpr size_t kMonitorHistoryMax = 600;

bool MonitorDelay(int duration_ms) {
    while (duration_ms > 0 && !g_monitor_stop.load()) {
        int step = duration_ms > 200 ? 200 : duration_ms;
        vTaskDelay(pdMS_TO_TICKS(step));
        duration_ms -= step;
    }
    return !g_monitor_stop.load();
}

bool MonitorWaitForIdle(int timeout_ms) {
    int waited = 0;
    bool stop_listening_sent = false;
    auto& app = Application::GetInstance();
    while (waited < timeout_ms && !g_monitor_stop.load()) {
        auto state = app.GetDeviceState();
        if (state == kDeviceStateIdle) {
            return true;
        }
        // 普通语音对话结束后设备可能停留在 listening 等下一句话，
        // 主动停止聆听回到 idle，避免后台任务一直被视为“设备忙”而跳过拍照。
        if (state == kDeviceStateListening && !stop_listening_sent) {
            app.StopListening();
            stop_listening_sent = true;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
        waited += 200;
    }
    return app.GetDeviceState() == kDeviceStateIdle;
}

std::string MonitorCleanText(const std::string& input, size_t max_bytes) {
    std::string out;
    out.reserve(input.size());
    for (unsigned char c : input) {
        if (c == '"' || c == '\\') {
            continue;
        }
        if (c < 0x20) {
            if (!out.empty() && out.back() != ' ') out.push_back(' ');
            continue;
        }
        out.push_back(static_cast<char>(c));
    }
    if (out.size() > max_bytes) {
        out.resize(max_bytes);
        while (!out.empty() && (static_cast<unsigned char>(out.back()) & 0xC0) == 0x80) {
            out.pop_back();
        }
        if (!out.empty() && (static_cast<unsigned char>(out.back()) & 0x80) != 0) {
            out.pop_back();
        }
    }
    return out;
}

void MonitorAppendHistory(int round, const std::string& observed) {
    std::lock_guard<std::mutex> lock(g_monitor_mutex);
    g_monitor_history += "第" + std::to_string(round) + "次：" + observed + "\n";
    if (g_monitor_history.size() > kMonitorHistoryMax) {
        g_monitor_history.erase(0, g_monitor_history.size() - kMonitorHistoryMax);
    }
    g_monitor_last_observed = observed;
}

void MonitorTask(void* arg) {
    int total_rounds = reinterpret_cast<intptr_t>(arg);
    const int interval_ms = g_monitor_interval_ms;
    std::string task_text;
    {
        std::lock_guard<std::mutex> lock(g_monitor_mutex);
        task_text = g_monitor_task_text;
    }

    int round = 0;
    while (!g_monitor_stop.load()) {
        ++round;
        // 第一轮立即拍一张，后面再按间隔执行，方便确认任务真的在跑
        if (round > 1 && !MonitorDelay(interval_ms)) {
            break;
        }
        if (!MonitorWaitForIdle(20000)) {
            ESP_LOGW(TAG, "Monitor round %d skipped: device busy", round);
            if (total_rounds > 0 && round >= total_rounds) break;
            continue;
        }

        std::string previous;
        {
            std::lock_guard<std::mutex> lock(g_monitor_mutex);
            previous = g_monitor_last_observed;
        }

        std::string observed;
        {
            std::lock_guard<std::mutex> camera_lock(g_camera_lock);
            auto* camera = static_cast<Esp32Camera*>(Board::GetInstance().GetCamera());
            if (camera != nullptr && camera->Capture()) {
                std::string question = "请根据这张照片回答下面的监控问题：" + task_text +
                                       "。只用简短中文描述你实际看到的状态和变化，不要猜、不要编造。";
                auto result = camera->Explain(MonitorCleanText(question, 500));
                if (result) {
                    observed = MonitorCleanText(*result, 360);
                    ESP_LOGI(TAG, "Monitor round %d photo: %s", round, observed.c_str());
                } else {
                    ESP_LOGW(TAG, "Monitor round %d photo analysis failed: %s",
                             round, result.error().c_str());
                }
            } else {
                ESP_LOGW(TAG, "Monitor round %d camera capture failed", round);
            }
        }

        if (g_monitor_stop.load()) {
            break;
        }
        std::string record = observed.empty() ? "拍照完成，但画面分析失败，这次没看清" : observed;
        MonitorAppendHistory(round, record);
        g_monitor_rounds_done.store(round);

        std::string prompt = "这是固件定时监控任务，第 " + std::to_string(round) + " 次。";
        if (total_rounds > 0) {
            prompt += "总共 " + std::to_string(total_rounds) + " 次。";
        }
        prompt += " 用户的任务要求：" + task_text + "。";
        prompt += " 摄像头这次拍到的状态：" + record + "。";
        if (!previous.empty()) {
            prompt += " 上一次记录的状态：" + previous + "。";
        }
        prompt += " 请按用户的任务要求，用一两句自然口语中文直接提醒或播报；如果状态有变化要指出来。"
                  "不要提到系统、摄像头、照片或这段指令，不要照读状态原文。";

        if (!MonitorWaitForIdle(5000)) {
            ESP_LOGW(TAG, "Monitor round %d skipped speak: device busy", round);
        } else {
            Application::GetInstance().SpeakTextPrompt(MonitorCleanText(prompt, 1500));
            ESP_LOGI(TAG, "Monitor round %d prompt sent", round);
        }

        if (total_rounds > 0 && round >= total_rounds) {
            break;
        }
    }

    g_monitor_active.store(false);
    g_monitor_stop.store(false);
    vTaskDelete(nullptr);
}

bool MonitorStart(const std::string& task_text, int interval_seconds, int duration_minutes) {
    std::string clean_task = MonitorCleanText(task_text, 300);
    if (clean_task.empty()) {
        return false;
    }
    if (g_monitor_active.exchange(true)) {
        return false;
    }
    int total_rounds = -1;
    if (duration_minutes > 0) {
        total_rounds = (duration_minutes * 60) / interval_seconds;
        if (total_rounds < 1) total_rounds = 1;
    }
    g_monitor_stop.store(false);
    g_monitor_rounds_done.store(0);
    g_monitor_interval_ms = interval_seconds * 1000;
    {
        std::lock_guard<std::mutex> lock(g_monitor_mutex);
        g_monitor_task_text = clean_task;
        g_monitor_last_observed.clear();
        g_monitor_history.clear();
    }
    if (xTaskCreate(MonitorTask, "monitor_task", 12288,
                    reinterpret_cast<void*>(static_cast<intptr_t>(total_rounds)), 3, nullptr) != pdPASS) {
        g_monitor_active.store(false);
        return false;
    }
    ESP_LOGI(TAG, "Monitor started: %d rounds, interval %ds, task=%s",
             total_rounds, interval_seconds, clean_task.c_str());
    return true;
}

void MonitorStop() {
    g_monitor_stop.store(true);
}

std::string MonitorStatusText() {
    std::lock_guard<std::mutex> lock(g_monitor_mutex);
    std::string out = g_monitor_active.load() ? "监控任务运行中" : "监控任务未运行";
    out += "，已完成 " + std::to_string(g_monitor_rounds_done.load()) + " 次。";
    if (!g_monitor_task_text.empty()) {
        out += "任务：" + g_monitor_task_text + "。";
    }
    if (!g_monitor_last_observed.empty()) {
        out += "最近一次状态：" + g_monitor_last_observed + "。";
    }
    if (!g_monitor_history.empty()) {
        out += "历史记录：" + g_monitor_history;
    }
    return out;
}

// ============================================================================
// 局域网摄像头网页：手机/电脑浏览器打开 http://设备IP:8080
//   /             自动刷新抓拍画面的网页
//   /capture.jpg  抓拍一张当前 JPEG
//   /stream       标准 MJPEG 流
// ============================================================================
httpd_handle_t g_camera_httpd = nullptr;

std::string CameraWebIpText() {
    auto ip = WifiManager::GetInstance().GetIpAddress();
    return ip.empty() ? std::string("未联网") : ip;
}

esp_err_t CameraRootHandler(httpd_req_t* req) {
    std::string ip = CameraWebIpText();
    std::string html =
        "<!doctype html><html><head><meta charset=\"utf-8\">"
        "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
        "<title>小智摄像头</title><style>"
        "body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}"
        "img{width:100%;max-width:640px;height:auto;background:#222;margin-top:8px}"
        "a{color:#6cf}p{margin:8px}"
        "</style></head><body><h2>小智摄像头</h2>"
        "<p>设备地址：<b>" + ip + ":8080</b></p>"
        "<img id=\"cam\" src=\"/capture.jpg\" alt=\"摄像头画面\">"
        "<p><a href=\"/capture.jpg\" download=\"capture.jpg\">保存当前抓拍</a>"
        " · <a href=\"/stream\">MJPEG 实时流</a></p>"
        "<p id=\"st\">自动刷新中...</p><script>"
        "const img=document.getElementById('cam');let busy=false;"
        "function refresh(){if(busy)return;busy=true;img.src='/capture.jpg?t='+Date.now();}"
        "img.onload=function(){busy=false;document.getElementById('st').textContent='已更新 '+new Date().toLocaleTimeString();};"
        "img.onerror=function(){busy=false;document.getElementById('st').textContent='抓拍失败，稍后重试';};"
        "setInterval(refresh,800);"
        "</script></body></html>";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, html.c_str(), html.size());
}

esp_err_t CameraCaptureHandler(httpd_req_t* req) {
    auto* camera = static_cast<Esp32Camera*>(Board::GetInstance().GetCamera());
    if (camera == nullptr) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "camera not ready");
    }
    std::vector<uint8_t> jpeg;
    bool ok = false;
    {
        std::lock_guard<std::mutex> camera_lock(g_camera_lock);
        ok = camera->CaptureJpeg(jpeg);
    }
    if (!ok) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "capture failed");
    }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
    return httpd_resp_send(req, reinterpret_cast<const char*>(jpeg.data()), jpeg.size());
}

esp_err_t CameraStreamHandler(httpd_req_t* req) {
    auto* camera = static_cast<Esp32Camera*>(Board::GetInstance().GetCamera());
    if (camera == nullptr) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "camera not ready");
    }
    httpd_resp_set_type(req, "multipart/x-mixed-replace; boundary=frame");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    std::vector<uint8_t> jpeg;
    while (true) {
        bool ok = false;
        {
            std::lock_guard<std::mutex> camera_lock(g_camera_lock);
            ok = camera->CaptureJpeg(jpeg);
        }
        if (!ok) {
            vTaskDelay(pdMS_TO_TICKS(300));
            continue;
        }
        char part[128];
        int n = snprintf(part, sizeof(part),
                         "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                         static_cast<unsigned>(jpeg.size()));
        if (httpd_resp_send_chunk(req, part, n) != ESP_OK ||
            httpd_resp_send_chunk(req, reinterpret_cast<const char*>(jpeg.data()), jpeg.size()) != ESP_OK ||
            httpd_resp_send_chunk(req, "\r\n", 2) != ESP_OK) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(120));
    }
    return ESP_OK;
}

void StartCameraWebServer() {
    if (g_camera_httpd != nullptr) {
        return;
    }
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 8080;
    config.ctrl_port = 32770;
    config.max_open_sockets = 4;
    config.lru_purge_enable = true;
    config.stack_size = 10240;

    httpd_uri_t root_uri = {};
    root_uri.uri = "/";
    root_uri.method = HTTP_GET;
    root_uri.handler = CameraRootHandler;

    httpd_uri_t capture_uri = {};
    capture_uri.uri = "/capture.jpg";
    capture_uri.method = HTTP_GET;
    capture_uri.handler = CameraCaptureHandler;

    httpd_uri_t stream_uri = {};
    stream_uri.uri = "/stream";
    stream_uri.method = HTTP_GET;
    stream_uri.handler = CameraStreamHandler;

    httpd_handle_t server = nullptr;
    if (httpd_start(&server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Camera web server start failed on port 8080");
        return;
    }
    g_camera_httpd = server;
    httpd_register_uri_handler(server, &root_uri);
    httpd_register_uri_handler(server, &capture_uri);
    httpd_register_uri_handler(server, &stream_uri);
    ESP_LOGI(TAG, "Camera web server started: http://<device-ip>:8080/");
}

void RegisterReplacementTools() {
    auto& mcp = McpServer::GetInstance();
    // 覆盖板级文件里旧版监控工具（旧版可能停在 listening 导致任务一直跳过拍照）
    mcp.RemoveTool("self.monitor.start");
    mcp.RemoveTool("self.monitor.stop");
    mcp.RemoveTool("self.monitor.status");

    mcp.AddTool("self.camera.web_url",
        "获取局域网查看摄像头的网页地址和远程抓拍地址。用户问怎么远程看摄像头、摄像头网页地址是多少时调用。",
        PropertyList(),
        [](const PropertyList&) -> ToolResult {
            std::string ip = WifiManager::GetInstance().GetIpAddress();
            if (ip.empty()) {
                return std::string("设备还没连上 WiFi，暂时没有局域网地址");
            }
            return std::string("摄像头网页地址：http://") + ip +
                   ":8080/ ，单张抓拍地址：http://" + ip + ":8080/capture.jpg";
        });

    mcp.AddTool("self.monitor.start",
        "开始万能定时监控任务：固件本地计时，每隔 interval_seconds 秒自动拍照一次，理解并记录画面状态，再按 task 的要求让大模型生成对应的口语播报或提醒。"
        "凡是用户要求盯着某物/某人、定时拍照记录状态、每隔几分钟播报一次、叫醒并查看是否起床等需要持续执行的任务都用这个工具。"
        "task 必须写清楚看什么、怎么判断、看到不同状态该说什么；duration_minutes 为 0 表示一直执行到用户喊停，大于 0 表示执行这么多分钟后自动结束。",
        PropertyList({
            Property("task", kPropertyTypeString, "观察画面中有什么，并简要告诉我当前状态"),
            Property("interval_seconds", kPropertyTypeInteger, 60, 5, 3600),
            Property("duration_minutes", kPropertyTypeInteger, 0, 0, 1440),
        }),
        [](const PropertyList& p) -> ToolResult {
            std::string task = p["task"].value<std::string>();
            int interval_seconds = p["interval_seconds"].value<int>();
            int duration_minutes = p["duration_minutes"].value<int>();
            if (task.empty()) {
                return std::unexpected("task 不能为空，要写清楚盯什么、怎么播报");
            }
            if (!MonitorStart(task, interval_seconds, duration_minutes)) {
                return std::unexpected("已经有一个监控任务在运行，请先停止再开始新的");
            }
            if (duration_minutes > 0) {
                int rounds = (duration_minutes * 60) / interval_seconds;
                if (rounds < 1) rounds = 1;
                return std::string("已开始定时监控：共 ") + std::to_string(rounds) + " 次，每 " +
                       std::to_string(interval_seconds) + " 秒一次，每次拍照后按任务要求播报。";
            }
            return std::string("已开始持续监控：每 ") + std::to_string(interval_seconds) +
                   " 秒拍照一次并按任务要求播报，直到你说停止。";
        });

    mcp.AddTool("self.monitor.stop",
        "停止正在运行的定时监控/定时拍照/定时叫醒任务。用户说停止监控、别盯了、停止拍照、取消叫醒时调用。",
        PropertyList(),
        [](const PropertyList&) -> ToolResult {
            if (!g_monitor_active.load()) {
                return std::string("当前没有正在运行的监控任务");
            }
            MonitorStop();
            return std::string("已停止定时监控任务");
        });

    mcp.AddTool("self.monitor.status",
        "查询当前定时监控任务的状态和最近记录。用户问还在盯吗、刚才拍到了什么、监控记录时调用。",
        PropertyList(),
        [](const PropertyList&) -> ToolResult {
            return MonitorStatusText();
        });
}

void CameraWebMonitorInitTask(void*) {
    vTaskDelay(pdMS_TO_TICKS(1500));
    RegisterReplacementTools();
    // 等 WiFi 拿到 IP 后再启动 HTTP 服务
    while (true) {
        if (!WifiManager::GetInstance().GetIpAddress().empty()) {
            StartCameraWebServer();
            if (g_camera_httpd != nullptr) {
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    vTaskDelete(nullptr);
}

}  // namespace

__attribute__((constructor)) void StartCameraWebMonitorInit() {
    xTaskCreate(CameraWebMonitorInitTask, "cam_web_init", 4096, nullptr, 2, nullptr);
}
