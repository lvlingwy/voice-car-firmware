#ifndef CAMERA_ACTIONS_H
#define CAMERA_ACTIONS_H

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <string>

// 串行化主控侧访问 ESP32-CAM 从机的短 HTTP 请求（/capture、/led、/report）。
// 从机侧 /stream 持续推流期间会独立互斥 /capture，主控不转发视频流。
SemaphoreHandle_t CameraBusMutex();

class CameraBusLock {
public:
    explicit CameraBusLock(uint32_t timeout_ms = 5000);
    ~CameraBusLock();
    CameraBusLock(const CameraBusLock&) = delete;
    CameraBusLock& operator=(const CameraBusLock&) = delete;
    bool Acquired() const { return acquired_; }
private:
    bool acquired_ = false;
};

// 从机代理 + 本地双臂桥接（2026-12-31 重构）：
//   · 双臂舵机与情绪/舞蹈动画已全部迁移到主控 ArmServo，零 HTTP、零跨板延迟；
//   · 从机 ESP32-CAM 只做「眼睛」：/capture 单帧（云端视觉识别/人脸角色）、
//     /stream 实时 MJPEG（手机/电脑按需查看与本地视觉分析）、/led 补光灯、/report 状态接收。
//   · 本类保留原接口名，负责把主控状态按 2s 周期推给从机网页显示，并转发补光灯指令。
class CameraActions {
public:
    // capture_url: 取图地址 http://host/capture，用于派生主机地址
    explicit CameraActions(const std::string& capture_url);
    ~CameraActions() = default;

    void SetCaptureUrl(const std::string& capture_url);

    // left/right: 抬举角 20~160，-1=不变（直接驱动主控本地舵机）
    // led: 0关/1开，-1=不变（经 HTTP /led 转发从机补光灯）
    bool Send(int left = -1, int right = -1, int led = -1);

    bool Center();      // 双臂自然下垂
    bool Greet();       // 单臂平举
    bool Celebrate();   // 双臂高举

    // 异步设置双臂姿态（非阻塞，可在低栈任务调用）
    bool QueueArmPose(int left, int right);

    // 异步播放本地具名动画（帧表已随 ArmServo 迁到主控）
    bool PlayAnimation(const char* name);

    // 把主控状态推送到从机 /report，供手机网页显示（ASCII 短词，无需 URL 中文编码）
    bool ReportCarState(int battery, bool charging, const char* state, const char* motor);

    const std::string& HostUrl() const { return host_url_; }
    static int ClampAngle(int a);

private:
    std::string host_url_;   // 例如 http://192.168.10.110
    static std::string DeriveHostUrl(const std::string& capture_url);
    bool GetWithParams(const std::string& path_and_query, uint32_t timeout_ms = 1500);
};

#endif // CAMERA_ACTIONS_H
