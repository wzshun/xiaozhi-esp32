#pragma once
#include "sdkconfig.h"

#include <lvgl.h>
#include <esp_heap_caps.h>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "camera.h"
#include "esp_camera.h"
#include "jpg/image_to_jpeg.h"

struct JpegChunk {
    uint8_t* data;
    size_t len;
};

class Esp32Camera : public Camera {
private:
    bool streaming_on_ = false;
    bool swap_bytes_enabled_ = true;  // Swap pixel byte order for RGB565, enabled by default
    std::string explain_url_;
    std::string explain_token_;
    std::thread encoder_thread_;
    camera_fb_t* current_fb_ = nullptr;
    uint8_t* encode_buf_ = nullptr;  // Buffer for JPEG encoding (with optional byte swap)
    size_t encode_buf_size_ = 0;
    // 惰性初始化：驱动只在真正拍照时才打开，避免摄像头 DMA 常驻占用 PSRAM 带宽
    camera_config_t config_{};
    bool inited_ = false;
    std::recursive_mutex capture_mutex_;
    bool EnsureInit();
    void ReleaseStream();

public:
    Esp32Camera(const camera_config_t& config);
    ~Esp32Camera();

    virtual void SetExplainUrl(const std::string& url, const std::string& token) override;
    virtual bool Capture() override;
    virtual bool SetHMirror(bool enabled) override;
    virtual bool SetVFlip(bool enabled) override;
    virtual bool SetSwapBytes(bool enabled) override;
    virtual std::expected<std::string, std::string> Explain(const std::string& question) override;
    std::expected<std::string, std::string> Explain(const std::string& question,
                                                    const std::string& url,
                                                    const std::string& token) override;

    // 给网页远程抓拍/MJPEG 用：抓一帧并编码成 JPEG，不刷新 LCD 预览，避免连续刷新拖慢显示
    bool CaptureJpeg(std::vector<uint8_t>& out, uint8_t quality = 80) {
        std::lock_guard<std::recursive_mutex> lock(capture_mutex_);
        if (!EnsureInit()) {
            return false;
        }
        for (int i = 0; i < 2; ++i) {
            if (current_fb_) {
                esp_camera_fb_return(current_fb_);
                current_fb_ = nullptr;
            }
            current_fb_ = esp_camera_fb_get();
            if (!current_fb_) {
                return false;
            }
        }
        const uint16_t w = current_fb_->width;
        const uint16_t h = current_fb_->height;
        v4l2_pix_fmt_t fmt;
        switch (current_fb_->format) {
            case PIXFORMAT_RGB565: fmt = V4L2_PIX_FMT_RGB565; break;
            case PIXFORMAT_YUV422: fmt = V4L2_PIX_FMT_YUYV; break;
            case PIXFORMAT_YUV420: fmt = V4L2_PIX_FMT_YUV420; break;
            case PIXFORMAT_GRAYSCALE: fmt = V4L2_PIX_FMT_GREY; break;
            case PIXFORMAT_JPEG: fmt = V4L2_PIX_FMT_JPEG; break;
            case PIXFORMAT_RGB888: fmt = V4L2_PIX_FMT_RGB24; break;
            default: return false;
        }
        uint8_t* src = current_fb_->buf;
        size_t src_len = current_fb_->len;
        if (current_fb_->format == PIXFORMAT_RGB565) {
            const size_t pixel_count = static_cast<size_t>(w) * h;
            const size_t data_size = pixel_count * 2;
            if (encode_buf_size_ < data_size) {
                if (encode_buf_) {
                    heap_caps_free(encode_buf_);
                    encode_buf_ = nullptr;
                    encode_buf_size_ = 0;
                }
                encode_buf_ = static_cast<uint8_t*>(
                    heap_caps_malloc(data_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
                if (!encode_buf_) {
                    return false;
                }
                encode_buf_size_ = data_size;
            }
            uint16_t* src16 = reinterpret_cast<uint16_t*>(current_fb_->buf);
            uint16_t* dst16 = reinterpret_cast<uint16_t*>(encode_buf_);
            if (swap_bytes_enabled_) {
                for (size_t i = 0; i < pixel_count; ++i) {
                    dst16[i] = __builtin_bswap16(src16[i]);
                }
            } else {
                memcpy(encode_buf_, current_fb_->buf, data_size);
            }
            src = encode_buf_;
            src_len = data_size;
        }
        uint8_t* jpeg_data = nullptr;
        size_t jpeg_size = 0;
        bool ok = image_to_jpeg(src, src_len, w, h, fmt, quality, &jpeg_data, &jpeg_size);
        if (!ok || jpeg_data == nullptr || jpeg_size == 0) {
            free(jpeg_data);
            return false;
        }
        out.assign(jpeg_data, jpeg_data + jpeg_size);
        free(jpeg_data);
        return true;
    }
};
