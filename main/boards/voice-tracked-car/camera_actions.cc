#include "camera_actions.h"
#include "arm_servo.h"
#include "board.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <cstdio>

#define TAG "CameraActions"

SemaphoreHandle_t CameraBusMutex() {
    // C++11 保证函数内静态变量初始化线程安全且只执行一次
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
    : host_url_(DeriveHostUrl(capture_url)) {
    ArmServo::GetInstance().Initialize();
    ESP_LOGI(TAG, "从机主机地址: %s（双臂已本地化）", host_url_.c_str());
}

void CameraActions::SetCaptureUrl(const std::string& capture_url) {
    host_url_ = DeriveHostUrl(capture_url);
    ESP_LOGI(TAG, "Camera host updated: %s", host_url_.c_str());
}

std::string CameraActions::DeriveHostUrl(const std::string& capture_url) {
    std::string base = capture_url;
    size_t pos = base.find("://");
    if (pos != std::string::npos) {
        size_t slash = base.find('/', pos + 3);
        if (slash != std::string::npos) {
            base = base.substr(0, slash);
        }
    }
    return base;
}

int CameraActions::ClampAngle(int a) {
    return ArmServo::ClampLift(a);
}

bool CameraActions::GetWithParams(const std::string& path_and_query, uint32_t timeout_ms) {
    if (host_url_.empty() || path_and_query.empty()) return false;
    auto network = Board::GetInstance().GetNetwork();
    if (network == nullptr) return false;

    std::string url = host_url_ + path_and_query;
    CameraBusLock lock(timeout_ms + 200);
    if (!lock.Acquired()) return false;

    auto http = network->CreateHttp(3);
    http->SetTimeout(timeout_ms);   // 真正的 HTTP 超时（毫秒），不是 CreateHttp 的连接 ID
    auto opened = http->Open("GET", url);
    if (!opened) {
        http->Close();
        return false;
    }
    auto status = http->GetStatusCode();
    bool ok = status && *status == 200;
    http->ReadAll();
    http->Close();
    return ok;
}

bool CameraActions::Send(int left, int right, int led) {
    if (left >= 0 || right >= 0) {
        ArmServo::GetInstance().SetPose(left, right);
    }
    if (led >= 0) {
        return GetWithParams(std::string("/led?on=") + (led ? "1" : "0"));
    }
    return true;
}

bool CameraActions::Center() {
    ArmServo::GetInstance().Center();
    return true;
}

bool CameraActions::Greet() {
    ArmServo::GetInstance().SetPose(90, 20);
    return true;
}

bool CameraActions::Celebrate() {
    ArmServo::GetInstance().SetPose(160, 160);
    return true;
}

bool CameraActions::QueueArmPose(int left, int right) {
    ArmServo::GetInstance().SetPose(left, right);
    return true;
}

bool CameraActions::PlayAnimation(const char* name) {
    return ArmServo::GetInstance().PlayAnimation(name);
}

bool CameraActions::ReportCarState(int battery, bool charging, const char* state, const char* motor) {
    if (host_url_.empty()) return false;
    char path[192];
    int l = ArmServo::GetInstance().LeftLift();
    int r = ArmServo::GetInstance().RightLift();
    snprintf(path, sizeof(path),
             "/report?bat=%d&chg=%d&state=%s&motor=%s&arm=%d/%d",
             battery, charging ? 1 : 0,
             state ? state : "idle", motor ? motor : "idle", l, r);
    // 2s 一次的轻量状态同步：短超时，绝不影响 /capture 和音频线程
    return GetWithParams(path, 1200);
}
