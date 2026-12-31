#ifndef PHONE_REMOTE_H
#define PHONE_REMOTE_H

#include <esp_http_server.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <atomic>
#include <string>

// 手机局域网遥控服务（基于 ESP-IDF 内置 esp_http_server）
// ---------------------------------------------------------------------------
// 设计目标：不动小智官方核心代码，不转发摄像头 JPEG，尽量低资源占用，避免
// 重现唤醒/听歌时的电流与内存峰峰值重启。
//   - 监听 8080（80 端口留给配网 AP），仅局域网可达，最多 2 个连接；
//   - GET  /          返回嵌在固件里的手机适配遥控页（摇杆 + 双臂 + 情绪 + 画面）；
//   - GET  /status    返回轮子/电池/对话状态 JSON；
//   - POST /cmd       接收 key=value 指令（drive / stop / arm / emotion / flash）；
//   - 摇杆连续驱动由 MotorController::Drive() 的 700ms 软件看门狗兜底，
//     手机锁屏或断网后自动停车；摄像头画面由手机直连 ESP32-CAM 从机 /capture，
//     绕开小智官方视觉接口 429 限流，且不占主控内存/CPU。
class PhoneRemote {
public:
    struct Handlers {
        void (*drive)(int left, int right) = nullptr;   // 连续差速，±1000
        void (*stop)() = nullptr;                       // 停车并恢复状态联动
        void (*arm)(int left, int right) = nullptr;     // 抬举角 20~160，-1=保持
        void (*emotion)(const char* name) = nullptr;
        void (*flash)(bool on) = nullptr;
        std::string (*camera_base_url)() = nullptr;     // 如 http://192.168.10.110
        std::string (*status_json)() = nullptr;
    };

    static PhoneRemote& GetInstance();
    void Initialize(const Handlers& handlers);

private:
    PhoneRemote() = default;
    ~PhoneRemote() = default;
    PhoneRemote(const PhoneRemote&) = delete;
    PhoneRemote& operator=(const PhoneRemote&) = delete;

    static esp_err_t HandleRoot(httpd_req_t* req);
    static esp_err_t HandleStatus(httpd_req_t* req);
    static esp_err_t HandleCmd(httpd_req_t* req);
    static void WatchdogTask(void* arg);
    static std::string RenderPage(const std::string& cam_base);

    Handlers handlers_;
    httpd_handle_t server_ = nullptr;
    std::atomic<bool> driving_{false};
    std::atomic<TickType_t> last_drive_tick_{0};
};

#endif // PHONE_REMOTE_H
