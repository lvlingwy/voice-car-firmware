#ifndef NETWORK_CAMERA_H
#define NETWORK_CAMERA_H

#include "camera.h"

#include <cstdint>
#include <cstddef>
#include <expected>
#include <string>
#include <vector>

// 网络摄像头：图像来自另一块 ESP32-CAM（纯视频服务，局域网 /capture 端点返回单帧 JPEG）。
//
// 默认主控不向小智暴露本对象（config.h: MAINBOARD_CLOUD_VISION_ENABLED=0），
// 眼睛功能移交边缘盒子；本类保留并加固为「安全降级」实现，供将来显式开启时：
//  - 短超时（取图 <=2.5s，上传 <=6s），绝不长时间占用 MCP/通信任务；
//  - 连续失败 3 次自动熔断 30s，从机不可用时快速失败，不影响唤醒与主控稳定；
//  - 旋转前检查可用内存，内存紧张直接跳过旋转上传原帧。
class NetworkCamera : public Camera {
public:
    // capture_url: 从机单帧 JPEG 地址，例如 http://192.168.10.110/capture
    // user/pass: CameraWebServer 的 HTTP Basic 认证（默认 admin/admin，留空则不发送）
    NetworkCamera(const std::string& capture_url,
                  const std::string& user = "",
                  const std::string& pass = "");
    ~NetworkCamera() override;

    void SetExplainUrl(const std::string& url, const std::string& token) override;
    bool Capture() override;
    bool SetHMirror(bool enabled) override;   // 镜像在从机侧设置，这里记录状态
    bool SetVFlip(bool enabled) override;     // 翻转在从机侧设置，这里记录状态

    std::expected<std::string, std::string> Explain(const std::string& question) override;
    std::expected<std::string, std::string> Explain(const std::string& question,
                                                    const std::string& url,
                                                    const std::string& token) override;

    const std::string& CaptureUrl() const { return capture_url_; }
    bool HasFrame() const { return !jpeg_.empty(); }
    void SetCaptureUrl(const std::string& url) { capture_url_ = url; }

    // 上传前把画面顺时针旋转指定角度，适配摄像头板横装导致的 90° 倾斜。
    // 仅接受 0 / 90 / 180 / 270，其他值会被忽略（保持当前值）。
    void SetRotation(int degrees);
    int  GetRotation() const { return rotation_; }

private:
    // 把 jpeg_ 原地替换为旋转后的 JPEG；rotation_==0 时直接返回不处理。
    bool RotateFrameIfNeeded();
    bool IsCircuitOpen() const;
    void RecordFailure();
    void RecordSuccess();

    std::string capture_url_;
    std::string auth_header_;
    std::string explain_url_;
    std::string explain_token_;
    std::vector<uint8_t> jpeg_;   // 最近一帧 JPEG
    bool hmirror_ = false;
    bool vflip_ = false;
    int  rotation_ = 0;           // 顺时针旋转角度：0/90/180/270
    int64_t rate_limit_until_us_ = 0;  // 429 限流冷却截止时刻（esp_timer 微秒），期间不再请求云端
    int consecutive_failures_ = 0;
    int64_t circuit_until_us_ = 0;     // 连续失败熔断截止时刻

    static constexpr int MAX_CONSECUTIVE_FAILURES = 3;
    static constexpr int64_t CIRCUIT_COOLDOWN_US = 30000000LL;  // 30s
};

#endif // NETWORK_CAMERA_H
