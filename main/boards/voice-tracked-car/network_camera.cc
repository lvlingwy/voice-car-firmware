#include "network_camera.h"
#include "board.h"
#include "system_info.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <algorithm>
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

bool NetworkCamera::Capture() {
    if (capture_url_.empty()) {
        ESP_LOGE(TAG, "Capture URL is empty");
        return false;
    }
    auto network = Board::GetInstance().GetNetwork();
    if (network == nullptr) {
        ESP_LOGE(TAG, "Network not ready");
        return false;
    }

    int64_t start = esp_timer_get_time();
    auto http = network->CreateHttp(3);
    if (!auth_header_.empty()) {
        http->SetHeader("Authorization", auth_header_);
    }
    auto opened = http->Open("GET", capture_url_);
    if (!opened) {
        ESP_LOGE(TAG, "GET capture failed: %s", opened.error().ToString().c_str());
        http->Close();
        return false;
    }
    auto status = http->GetStatusCode();
    if (!status || *status != 200) {
        ESP_LOGE(TAG, "Capture HTTP status error: %d", status ? *status : -1);
        http->Close();
        return false;
    }

    std::string body = http->ReadAll();
    http->Close();
    if (body.empty()) {
        ESP_LOGE(TAG, "Capture returned empty body");
        return false;
    }
    jpeg_.assign(body.begin(), body.end());
    ESP_LOGI(TAG, "Captured %u bytes in %ld ms from %s",
             (unsigned)jpeg_.size(), (long)((esp_timer_get_time() - start) / 1000),
             capture_url_.c_str());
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
        return std::unexpected("Failed to upload photo body");
    }
    ESP_LOGI(TAG, "Explain upload done: jpeg=%u bytes", (unsigned)jpeg_.size());

    auto status_code = http->GetStatusCode();
    if (!status_code || *status_code != 200) {
        ESP_LOGE(TAG, "Explain upload status: %d", status_code ? *status_code : -1);
        http->Close();
        return std::unexpected("Failed to upload photo");
    }
    std::string result = http->ReadAll();
    http->Close();
    return result;
}
