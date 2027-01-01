#include "network_camera.h"
#include "board.h"
#include "camera_actions.h"   // CameraBusLock：与 /led、/report 串行访问 ESP32-CAM 从机
#include "system_info.h"
#include "jpeg_to_image.h"
#include "image_to_jpeg.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <esp_heap_caps.h>
#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <cstring>

#define TAG "NetworkCamera"

NetworkCamera::NetworkCamera(const std::string& capture_url,
                             const std::string& user,
                             const std::string& pass)
    : capture_url_(capture_url) {
    // CameraWebServer 默认开启 Basic 认证（admin/admin）。构造 Basic 头需要 base64，
    // 这里用官方 component 可用的 mbedtls base64 之外的方式：若无凭据则不设置。
    // 若从机改成了免密（推荐），留空即可。
    if (!user.empty()) {
        // 简单起见仅提示；如需认证请在从机 CameraWebServer 源码里关闭 auth。
        ESP_LOGW(TAG, "HTTP Basic auth not auto-encoded; please disable auth on CameraWebServer");
    }
}

NetworkCamera::~NetworkCamera() = default;

void NetworkCamera::SetExplainUrl(const std::string& url, const std::string& token) {
    explain_url_ = url;
    explain_token_ = token;
}

bool NetworkCamera::IsCircuitOpen() const {
    if (circuit_until_us_ <= 0) {
        return false;
    }
    int64_t now_us = esp_timer_get_time();
    if (now_us < circuit_until_us_) {
        ESP_LOGW(TAG, "Circuit breaker active, %d s left",
                 (int)((circuit_until_us_ - now_us + 999999LL) / 1000000LL));
        return true;
    }
    // 冷却结束，半开放行一次探测
    return false;
}

void NetworkCamera::RecordFailure() {
    consecutive_failures_++;
    if (consecutive_failures_ >= MAX_CONSECUTIVE_FAILURES) {
        circuit_until_us_ = esp_timer_get_time() + CIRCUIT_COOLDOWN_US;
        ESP_LOGW(TAG, "Consecutive failures=%d, circuit breaker 30s",
                 consecutive_failures_);
    }
}

void NetworkCamera::RecordSuccess() {
    consecutive_failures_ = 0;
    circuit_until_us_ = 0;
}

bool NetworkCamera::Capture() {
    if (capture_url_.empty()) {
        ESP_LOGE(TAG, "Capture URL is empty");
        return false;
    }
    if (IsCircuitOpen()) {
        return false;
    }
    auto network = Board::GetInstance().GetNetwork();
    if (network == nullptr) {
        ESP_LOGE(TAG, "Network not ready");
        return false;
    }

    int64_t start = esp_timer_get_time();
    {
        // 取图路径严格限时限锁：从机被手机/边缘盒子占流或离线时快速失败，
        // 绝不拖住音频与唤醒线程
        CameraBusLock bus_lock(3000);
        if (!bus_lock.Acquired()) {
            ESP_LOGE(TAG, "Camera bus busy, skip capture");
            RecordFailure();
            return false;
        }
        auto http = network->CreateHttp(2);
        http->SetTimeout(2500);   // 锁内 HTTP 最多 2.5s
        if (!auth_header_.empty()) {
            http->SetHeader("Authorization", auth_header_);
        }
        auto opened = http->Open("GET", capture_url_);
        if (!opened) {
            ESP_LOGE(TAG, "GET capture failed: %s", opened.error().ToString().c_str());
            http->Close();
            RecordFailure();
            return false;
        }
        auto status = http->GetStatusCode();
        if (!status || *status != 200) {
            ESP_LOGE(TAG, "Capture HTTP status error: %d", status ? *status : -1);
            http->Close();
            RecordFailure();
            return false;
        }

        std::string body = http->ReadAll();
        http->Close();
        if (body.empty()) {
            ESP_LOGE(TAG, "Capture returned empty body");
            RecordFailure();
            return false;
        }
        jpeg_.assign(body.begin(), body.end());
    }
    RecordSuccess();
    ESP_LOGI(TAG, "Captured %u bytes in %ld ms from %s",
             (unsigned)jpeg_.size(), (long)((esp_timer_get_time() - start) / 1000),
             capture_url_.c_str());

    // 摄像头板横装时画面会倾斜，按配置顺时针旋转后再上传（rotation=0 时零开销跳过）。
    // 旋转放在锁外：它是主控本地 CPU 运算，不占用从机 HTTP 通道。
    if (!RotateFrameIfNeeded()) {
        ESP_LOGW(TAG, "Rotation failed; uploading original frame");
    }
    return true;
}

void NetworkCamera::SetRotation(int degrees) {
    if (degrees == 0 || degrees == 90 || degrees == 180 || degrees == 270) {
        rotation_ = degrees;
        ESP_LOGI(TAG, "Rotation set to %d degrees", rotation_);
    } else {
        ESP_LOGW(TAG, "Ignored invalid rotation %d (only 0/90/180/270)", degrees);
    }
}

bool NetworkCamera::RotateFrameIfNeeded() {
    if (rotation_ == 0 || jpeg_.empty()) {
        return true;  // 不需要旋转，视为成功
    }
    // 解码 RGB565 + 旋转缓冲 + 重编码峰值需 >1.2MB 堆；空间不足直接跳过旋转上传原帧，
    // 避免图像路径成为 OOM 重启的诱因
    size_t free_heap = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    if (free_heap < 1200 * 1024) {
        ESP_LOGW(TAG, "Skip rotation: low free heap %u bytes", (unsigned)free_heap);
        return false;
    }

    uint8_t* rgb = nullptr;
    size_t rgb_len = 0, width = 0, height = 0, stride = 0;
    esp_err_t err = jpeg_to_image(jpeg_.data(), jpeg_.size(),
                                  &rgb, &rgb_len, &width, &height, &stride);
    if (err != ESP_OK || rgb == nullptr) {
        ESP_LOGE(TAG, "Decode for rotation failed: 0x%x", (int)err);
        return false;
    }

    // jpeg_to_image 输出紧凑 RGB565_LE（stride = width*2，已去掉对齐填充）。
    const uint16_t* src = reinterpret_cast<const uint16_t*>(rgb);
    const size_t new_w = (rotation_ == 90 || rotation_ == 270) ? height : width;
    const size_t new_h = (rotation_ == 90 || rotation_ == 270) ? width : height;
    const size_t rotated_bytes = new_w * new_h * 2;
    uint8_t* rotated = static_cast<uint8_t*>(heap_caps_malloc(rotated_bytes, MALLOC_CAP_8BIT));
    if (rotated == nullptr) {
        ESP_LOGE(TAG, "Alloc rotated buffer failed (%u bytes)", (unsigned)rotated_bytes);
        heap_caps_free(rgb);
        return false;
    }
    uint16_t* dst = reinterpret_cast<uint16_t*>(rotated);

    // 逐像素映射到目标坐标（顺时针旋转）。switch 移出内层循环，按角度走连续指针步进。
    const uint16_t* row = src;
    if (rotation_ == 90) {
        for (size_t y = 0; y < height; ++y, row += width) {
            for (size_t x = 0; x < width; ++x) {
                dst[x * new_w + (height - 1 - y)] = row[x];
            }
        }
    } else if (rotation_ == 270) {
        for (size_t y = 0; y < height; ++y, row += width) {
            for (size_t x = 0; x < width; ++x) {
                dst[(width - 1 - x) * new_w + y] = row[x];
            }
        }
    } else if (rotation_ == 180) {
        uint16_t* drow = dst + (height - 1) * new_w + (width - 1);
        for (size_t y = 0; y < height; ++y, row += width, drow -= new_w) {
            for (size_t x = 0; x < width; ++x) {
                drow[-static_cast<ptrdiff_t>(x)] = row[x];
            }
        }
    } else {
        memcpy(dst, src, rotated_bytes);
    }
    heap_caps_free(rgb);

    // 编码回 JPEG（quality 80），替换原始帧。
    uint8_t* out_jpeg = nullptr;
    size_t out_len = 0;
    bool ok = image_to_jpeg(rotated, rotated_bytes,
                            static_cast<uint16_t>(new_w), static_cast<uint16_t>(new_h),
                            V4L2_PIX_FMT_RGB565, 80, &out_jpeg, &out_len);
    heap_caps_free(rotated);
    if (!ok || out_jpeg == nullptr || out_len == 0) {
        ESP_LOGE(TAG, "Encode rotated frame failed");
        free(out_jpeg);
        return false;
    }

    jpeg_.assign(out_jpeg, out_jpeg + out_len);
    free(out_jpeg);  // image_to_jpeg 用 malloc_psram 分配，与 free 配对
    ESP_LOGI(TAG, "Frame rotated %d°: %ux%u, %u bytes",
             rotation_, (unsigned)new_w, (unsigned)new_h, (unsigned)jpeg_.size());
    return true;
}

bool NetworkCamera::SetHMirror(bool enabled) {
    // 镜像由从机 CameraWebServer 网页端设置；这里仅记录，供状态查询与将来扩展。
    hmirror_ = enabled;
    return true;
}

bool NetworkCamera::SetVFlip(bool enabled) {
    vflip_ = enabled;
    return true;
}

std::expected<std::string, std::string> NetworkCamera::Explain(const std::string& question) {
    return Explain(question, explain_url_, explain_token_);
}

std::expected<std::string, std::string> NetworkCamera::Explain(const std::string& question,
                                                                const std::string& url,
                                                                const std::string& token) {
    if (url.empty()) {
        return std::unexpected("Image explain URL is not set");
    }
    if (jpeg_.empty()) {
        return std::unexpected("No frame captured (call Capture first)");
    }
    if (IsCircuitOpen()) {
        return std::unexpected("摄像头暂时不可用，稍后再试");
    }
    // 云端视觉接口 429 限流冷却期：不再发请求，直接告诉模型还要等多久，
    // 避免模型失败后立刻重试（会继续累加计数、把限流越拖越长）。
    int64_t now_us = esp_timer_get_time();
    if (now_us < rate_limit_until_us_) {
        int remain_s = static_cast<int>((rate_limit_until_us_ - now_us + 999999LL) / 1000000LL);
        ESP_LOGW(TAG, "Explain skipped: rate-limit cooldown, %d s left", remain_s);
        return std::unexpected("视觉识别服务限流冷却中，还需约 " + std::to_string(remain_s) +
                               " 秒才能再次上传，请稍等后再试");
    }

    const std::string boundary = "----ESP32_CAMERA_BOUNDARY";
    std::string head;
    head += "--" + boundary + "\r\n";
    head += "Content-Disposition: form-data; name=\"question\"\r\n\r\n";
    head += question + "\r\n";
    head += "--" + boundary + "\r\n";
    head += "Content-Disposition: form-data; name=\"file\"; filename=\"camera.jpg\"\r\n";
    head += "Content-Type: image/jpeg\r\n\r\n";
    const std::string tail = "\r\n--" + boundary + "--\r\n";

    auto network = Board::GetInstance().GetNetwork();
    if (network == nullptr) {
        return std::unexpected("Network not ready");
    }
    auto http = network->CreateHttp(3);
    http->SetTimeout(6000);   // 上传/等待云端不超过 6s，绝不长时间阻塞 MCP 任务
    http->SetHeader("Device-Id", SystemInfo::GetMacAddress().c_str());
    http->SetHeader("Client-Id", Board::GetInstance().GetUuid().c_str());
    if (!token.empty()) {
        http->SetHeader("Authorization", "Bearer " + token);
    }
    http->SetHeader("Content-Type", "multipart/form-data; boundary=" + boundary);
    http->SetHeader("Content-Length", std::to_string(head.size() + jpeg_.size() + tail.size()));

    if (auto opened = http->Open("POST", url); !opened) {
        ESP_LOGE(TAG, "Failed to open explain URL: %s", opened.error().ToString().c_str());
        http->Close();
        RecordFailure();
        return std::unexpected("Failed to upload photo");
    }

    auto write_all = [&http](const void* data, size_t size) -> bool {
        const char* ptr = static_cast<const char*>(data);
        while (size > 0) {
            auto written = http->Write(ptr, size);
            if (!written || *written <= 0 || static_cast<size_t>(*written) > size) {
                return false;
            }
            ptr += *written;
            size -= static_cast<size_t>(*written);
        }
        return true;
    };

    bool uploaded = write_all(head.data(), head.size()) &&
                    write_all(jpeg_.data(), jpeg_.size()) &&
                    write_all(tail.data(), tail.size());
    if (!uploaded) {
        ESP_LOGE(TAG, "Failed to upload photo body");
        http->Close();
        RecordFailure();
        return std::unexpected("Failed to upload photo body");
    }
    ESP_LOGI(TAG, "Explain upload done: jpeg=%u bytes", (unsigned)jpeg_.size());

    auto status_code = http->GetStatusCode();
    if (!status_code || *status_code != 200) {
        int code = status_code ? *status_code : -1;
        if (code == 429) {
            // 云端限流（Too Many Requests）。优先用响应里的 Retry-After（秒），否则默认 30 秒。
            int wait_s = 30;
            std::string ra = http->GetResponseHeader("Retry-After");
            if (!ra.empty()) {
                char* end = nullptr;
                long v = strtol(ra.c_str(), &end, 10);
                if (end != ra.c_str() && v > 0) wait_s = static_cast<int>(v);
            }
            if (wait_s < 5) wait_s = 5;
            if (wait_s > 600) wait_s = 600;
            rate_limit_until_us_ = esp_timer_get_time() + static_cast<int64_t>(wait_s) * 1000000LL;
            http->Close();
            ESP_LOGW(TAG, "Explain rate limited (429), cooldown %d s", wait_s);
            return std::unexpected("视觉识别服务限流（HTTP 429，请求太频繁），请约 " +
                                   std::to_string(wait_s) + " 秒后再让我看");
        }
        ESP_LOGE(TAG, "Explain upload status: %d", code);
        http->Close();
        RecordFailure();
        return std::unexpected("Failed to upload photo (HTTP " + std::to_string(code) + ")");
    }
    std::string result = http->ReadAll();
    http->Close();
    RecordSuccess();
    // 主动限流：成功上传后也设 6 秒最小间隔，防止连续唤醒/连续提问把云端额度打满触发 429；
    // 若云端仍返回 429，上面的分支会按 Retry-After 覆盖为更长的冷却（5~600s）。
    rate_limit_until_us_ = esp_timer_get_time() + 6000000LL;
    return result;
}
