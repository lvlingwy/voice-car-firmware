#include "camera_actions.h"
#include "board.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <algorithm>
#include <cstdio>
#include <cstring>

#define TAG "CameraActions"

static const size_t kAnimQueueLen = 8;
static const size_t kAnimNameSize = 32;
static const uint32_t kAnimTaskStack = 8192;   // HTTP 客户端需 >4KB，给足 8KB
static const UBaseType_t kAnimTaskPriority = 3; // 低优先级，不抢音频线程
static const uint32_t kHttpTimeoutMs = 5000;   // 从机 JPEG 抓帧+发送需要时间，3s 易误超时
// 注意：CreateHttp(int connect_id) 的参数是连接 ID，不是超时！
// 真正的 HTTP 超时要用 http->SetTimeout(ms)，否则是默认 30000ms。
// 持锁期间必须显式设短超时，避免一个卡住的请求把全局总线锁占住几十秒。

SemaphoreHandle_t CameraBusMutex() {
    // C++11 保证函数内静态变量初始化线程安全且只执行一次：
    // 唤醒瞬间 /action 与 /capture 可能首次并发调用，避免创建出两把锁导致互斥失效。
    static SemaphoreHandle_t mutex = xSemaphoreCreateMutex();
    return mutex;
}

CameraBusLock::CameraBusLock(uint32_t timeout_ms) {
    auto m = CameraBusMutex();
    if (m != nullptr) {
        acquired_ = (xSemaphoreTake(m, pdMS_TO_TICKS(timeout_ms)) == pdTRUE);
    }
}

CameraBusLock::~CameraBusLock() {
    if (acquired_) {
        xSemaphoreGive(CameraBusMutex());
    }
}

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
    // 抬举角度：20=下垂、90=水平前平举（舵机物理中位）、160=高举
    if (a < 20) return 20;
    if (a > 160) return 160;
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
    CameraBusLock lock(kHttpTimeoutMs);
    if (!lock.Acquired()) {
        ESP_LOGW(TAG, "Camera bus busy, skip action: %s", query.c_str());
        return false;
    }
    auto http = network->CreateHttp(3);
    http->SetTimeout(kHttpTimeoutMs);   // 真正设置 HTTP 超时（毫秒），与锁超时对齐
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

bool CameraActions::Send(int left, int right, int led) {
    std::string query;
    auto add = [&query](const char* key, int value) {
        if (value < 0) return;  // -1 = 不变
        if (!query.empty()) query += "&";
        query += key;
        query += "=";
        query += std::to_string(value);
    };
    add("left", left >= 0 ? ClampAngle(left) : -1);
    add("right", right >= 0 ? ClampAngle(right) : -1);
    add("led", led >= 0 ? (led ? 1 : 0) : -1);

    if (query.empty()) {
        return true;  // 没有任何参数，视为空操作成功
    }
    // 显式角度命令优先：清空待播动画队列里残留的 center/listen 等请求，
    // 否则先入队的 idle center 可能在举手命令之后才执行，把手动姿态立刻覆盖掉。
    if (left >= 0 || right >= 0) {
        if (anim_queue_ != nullptr) {
            xQueueReset(anim_queue_);
        }
    }
    ESP_LOGI(TAG, "Send action: %s", query.c_str());
    return GetWithParams(query);
}

bool CameraActions::Center() {
    return Send(20, 20, -1);  // 双臂自然下垂（静置保持）
}

bool CameraActions::Greet() {
    // 单臂平举打招呼
    return Send(90, 20, -1);
}

bool CameraActions::Celebrate() {
    // 双臂高举
    return Send(160, 160, -1);
}

bool CameraActions::QueueArmPose(int left, int right) {
    if (anim_queue_ == nullptr) return false;
    char item[kAnimNameSize] = {0};
    snprintf(item, sizeof(item), "@%d,%d", left, right);
    // 与动画一样：队列满时丢弃最旧条目，保证最新姿态立即生效
    BaseType_t queued = xQueueSend(anim_queue_, item, 0);
    if (queued != pdTRUE) {
        char dropped[kAnimNameSize];
        if (xQueueReceive(anim_queue_, dropped, 0) == pdTRUE) {
            queued = xQueueSend(anim_queue_, item, 0);
        }
    }
    if (queued != pdTRUE) {
        ESP_LOGW(TAG, "姿态队列入队失败: %s", item);
        return false;
    }
    return true;
}

bool CameraActions::PlayAnimation(const char* name) {
    if (name == nullptr || name[0] == '\0') return false;
    if (anim_queue_ == nullptr) return false;
    char item[kAnimNameSize] = {0};
    strncpy(item, name, kAnimNameSize - 1);
    // 非阻塞入队；队列满时丢弃最旧的一条，保证最新动画不被旧队列拖住
    BaseType_t queued = xQueueSend(anim_queue_, item, 0);
    if (queued != pdTRUE) {
        char dropped[kAnimNameSize];
        if (xQueueReceive(anim_queue_, dropped, 0) == pdTRUE) {
            queued = xQueueSend(anim_queue_, item, 0);
        }
        if (queued != pdTRUE) {
            ESP_LOGW(TAG, "动画入队失败，丢弃: %s", name);
            return false;
        }
        ESP_LOGW(TAG, "动画队列已满，丢弃最旧条目以播放: %s", name);
    }
    return true;
}

void CameraActions::AnimTask(void* arg) {
    auto* self = static_cast<CameraActions*>(arg);
    char name[kAnimNameSize];
    char last_name[kAnimNameSize] = {0};
    int64_t last_done_us = 0;
    while (true) {
        if (xQueueReceive(self->anim_queue_, name, portMAX_DELAY) == pdTRUE) {
            // '@L,R' 为异步姿态命令，直接执行并清掉后续排队动画
            if (name[0] == '@') {
                int l = -1, r = -1;
                if (sscanf(name + 1, "%d,%d", &l, &r) == 2) {
                    self->Send(l, r, -1);
                }
                continue;
            }
            // 连续状态切换（listen/think）会在 1~2 秒内重复投递同一动画，跳过短时间重复请求；
            // 但 center 永不去重，确保 idle 一定可靠停掉循环动画。
            int64_t now = esp_timer_get_time();
            bool is_center = (strcmp(name, "center") == 0);
            if (!is_center && last_name[0] != '\0' && strcmp(name, last_name) == 0 &&
                (now - last_done_us) < 1500000LL) {
                continue;
            }
            strncpy(last_name, name, sizeof(last_name) - 1);
            last_name[sizeof(last_name) - 1] = '\0';
            self->PlayAnimationSync(name);
            last_done_us = esp_timer_get_time();
        }
    }
}

bool CameraActions::PlayAnimationSync(const char* name) {
    if (name == nullptr || name[0] == '\0') return false;
    std::string query = std::string("anim=") + name;
    ESP_LOGI(TAG, "Play animation: %s", name);
    return GetWithParams(query);
}
