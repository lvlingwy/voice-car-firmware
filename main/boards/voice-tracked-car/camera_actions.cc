#include "camera_actions.h"
#include "board.h"

#include <esp_log.h>
#include <algorithm>
#include <cstring>

#define TAG "CameraActions"

static const size_t kAnimQueueLen = 8;
static const size_t kAnimNameSize = 32;
static const uint32_t kAnimTaskStack = 8192;   // HTTP 客户端需 >4KB，给足 8KB
static const UBaseType_t kAnimTaskPriority = 3; // 低优先级，不抢音频线程

CameraActions::CameraActions(const std::string& capture_url)
    : action_url_(DeriveActionUrl(capture_url)) {
    anim_queue_ = xQueueCreate(kAnimQueueLen, kAnimNameSize);
    if (anim_queue_ != nullptr) {
        xTaskCreate(AnimTask, "cam_anim", kAnimTaskStack, this, kAnimTaskPriority, &anim_task_);
    } else {
        ESP_LOGE(TAG, "动画队列创建失败，具名动画不可用");
    }
}

CameraActions::~CameraActions() {
    if (anim_task_ != nullptr) {
        vTaskDelete(anim_task_);
        anim_task_ = nullptr;
    }
    if (anim_queue_ != nullptr) {
        vQueueDelete(anim_queue_);
        anim_queue_ = nullptr;
    }
}

void CameraActions::SetCaptureUrl(const std::string& capture_url) {
    action_url_ = DeriveActionUrl(capture_url);
    ESP_LOGI(TAG, "Action URL updated: %s", action_url_.c_str());
}

std::string CameraActions::DeriveActionUrl(const std::string& capture_url) {
    // http://host:port/capture -> http://host:port/action
    std::string base = capture_url;
    size_t pos = base.find("://");
    if (pos != std::string::npos) {
        size_t slash = base.find('/', pos + 3);
        if (slash != std::string::npos) {
            base = base.substr(0, slash);
        }
    }
    if (base.empty()) {
        return "/action";
    }
    return base + "/action";
}

int CameraActions::ClampAngle(int a) {
    if (a < 10) return 10;
    if (a > 170) return 170;
    return a;
}

bool CameraActions::GetWithParams(const std::string& query) {
    if (action_url_.empty() || query.empty()) {
        return false;
    }
    auto network = Board::GetInstance().GetNetwork();
    if (network == nullptr) {
        ESP_LOGW(TAG, "Network not ready, skip action");
        return false;
    }

    std::string url = action_url_ + "?" + query;
    auto http = network->CreateHttp(3);
    auto opened = http->Open("GET", url);
    if (!opened) {
        ESP_LOGW(TAG, "GET action failed: %s", opened.error().ToString().c_str());
        http->Close();
        return false;
    }
    auto status = http->GetStatusCode();
    bool ok = status && *status == 200;
    // 读空响应体，让连接可复用；从机返回 "ok"/"no-param"，很短
    http->ReadAll();
    http->Close();
    if (!ok) {
        ESP_LOGW(TAG, "Action HTTP status: %d", status ? *status : -1);
    }
    return ok;
}

bool CameraActions::Send(int head, int left, int right, int led) {
    std::string query;
    auto add = [&query](const char* key, int value) {
        if (value < 0) return;  // -1 = 不变
        if (!query.empty()) query += "&";
        query += key;
        query += "=";
        query += std::to_string(value);
    };
    add("head", head >= 0 ? ClampAngle(head) : -1);
    add("left", left >= 0 ? ClampAngle(left) : -1);
    add("right", right >= 0 ? ClampAngle(right) : -1);
    add("led", led >= 0 ? (led ? 1 : 0) : -1);

    if (query.empty()) {
        return true;  // 没有任何参数，视为空操作成功
    }
    ESP_LOGI(TAG, "Send action: %s", query.c_str());
    return GetWithParams(query);
}

bool CameraActions::Center() {
    return Send(90, 90, 90, -1);
}

bool CameraActions::Greet() {
    // 双臂张开（举到两侧），头居中
    return Send(90, 160, 20, -1);
}

bool CameraActions::LookLeft() {
    return Send(30, -1, -1, -1);
}

bool CameraActions::LookRight() {
    return Send(150, -1, -1, -1);
}

bool CameraActions::Celebrate() {
    // 开心：双臂上举
    return Send(90, 160, 160, -1);
}

bool CameraActions::PlayAnimation(const char* name) {
    if (name == nullptr || name[0] == '\0') return false;
    if (anim_queue_ == nullptr) return false;
    char item[kAnimNameSize] = {0};
    strncpy(item, name, kAnimNameSize - 1);
    // 非阻塞入队：队列满时丢弃本次短动画，绝不阻塞调用方（尤其是 motor_state 任务）
    BaseType_t queued = xQueueSend(anim_queue_, item, 0);
    if (queued != pdTRUE) {
        ESP_LOGW(TAG, "动画队列已满，丢弃: %s", name);
        return false;
    }
    return true;
}

void CameraActions::AnimTask(void* arg) {
    auto* self = static_cast<CameraActions*>(arg);
    char name[kAnimNameSize];
    while (true) {
        if (xQueueReceive(self->anim_queue_, name, portMAX_DELAY) == pdTRUE) {
            self->PlayAnimationSync(name);
        }
    }
}

bool CameraActions::PlayAnimationSync(const char* name) {
    if (name == nullptr || name[0] == '\0') return false;
    std::string query = std::string("anim=") + name;
    ESP_LOGI(TAG, "Play animation: %s", name);
    return GetWithParams(query);
}
