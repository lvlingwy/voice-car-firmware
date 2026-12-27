#ifndef CAMERA_ACTIONS_H
#define CAMERA_ACTIONS_H

#include <string>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

// ESP32-CAM 从机的 WebServer 是单线程串行处理：/capture（取图，较慢）与 /action（动作/动画）
// 若同时发起，会互相阻塞、超时并导致后续请求错乱。用一把全局互斥锁把两类请求串行化。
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

// 摄像头从机动作客户端：把双臂舵机、补光灯的指令通过局域网 HTTP 发给 ESP32-CAM 从机。
// 头部舵机已取消，转头/朝向统一由底盘差速转向完成（self.car.head_turn）。
//
// 从机固件（CameraServoSlave.ino）暴露：
//   GET /action?left=&right=&led=
//   GET /action?anim=<name>
// 本类负责从 NETWORK_CAMERA_URL（形如 http://192.168.10.110/capture）派生出主机地址，
// 再拼接 /action 路径。舵机角度语义（抬举角）：20=自然下垂、90=水平前平举（舵机物理中位）、
// 160=高举；开机/待机/静置保持 20 下垂，需要动作时再抬起。从机内部自动镜像左臂舵机。
//
// 【重要】HTTP 客户端 esp_http_client 很吃栈（实测需 >4KB），绝不能在 2KB 的
// motor_state 任务里同步调用，否则进入 Idle 触发动画时会栈溢出 panic 重启。
// 因此具名动画 PlayAnimation() 改为：只把动画名入队、立即返回；真正的 HTTP
// 由内部 10KB 栈的 cam_anim 专用任务执行。Send() 仍为同步，只在 MCP 回调
// （协议任务，栈充足）里调用。
class CameraActions {
public:
    // capture_url: 取图地址 http://host/capture，用于派生主机
    explicit CameraActions(const std::string& capture_url);
    ~CameraActions();

    // 更新主机地址（当 set_camera_url 改变摄像头 IP 时同步调用）
    void SetCaptureUrl(const std::string& capture_url);

    // 同步发送动作（仅在栈充足的调用上下文使用，如 MCP 回调）。
    //   left/right: 抬举角 20~160（20 下垂 / 90 平举 / 160 高举）；传 -1 表示该通道不变
    //   led: 0 关 / 1 开；传 -1 表示不变
    bool Send(int left = -1, int right = -1, int led = -1);

    // 预设姿态（拟人联动用）
    bool Center();      // 双臂自然下垂（静置保持）
    bool Greet();       // 打招呼：单臂平举
    bool Celebrate();   // 开心：双臂高举

    // 异步设置双臂姿态：只入队、立即返回，由高栈 cam_anim 任务执行 HTTP。
    // 可在 motor_state / speech_arm 等低栈任务里安全调用；left/right 为抬举角，传 -1 表示不变。
    // 该命令会清空待播动画队列，并在从机侧取消正在播放的循环动画，保证姿态稳定保持。
    bool QueueArmPose(int left, int right);

    // 异步播放从机内置的具名动作序列：只入队、立即返回，不执行 HTTP。
    // name 可选: dance/happy/love/curious/angry/shy/sad/wakeup/listen/speak/think/center
    // 从机本地按时轴逐帧播放，与底盘脚本时长对齐，实现轮子+双臂联动。
    // 可在 2KB 的 motor_state 任务里安全调用。
    bool PlayAnimation(const char* name);

    const std::string& ActionUrl() const { return action_url_; }

    static int ClampAngle(int a);

private:
    std::string action_url_;   // 例如 http://192.168.10.110/action
    QueueHandle_t anim_queue_ = nullptr;
    TaskHandle_t  anim_task_  = nullptr;

    static std::string DeriveActionUrl(const std::string& capture_url);
    bool GetWithParams(const std::string& query);
    bool PlayAnimationSync(const char* name);  // 真正发 HTTP，只在 cam_anim 任务里调用
    static void AnimTask(void* arg);           // 高栈专用任务：消费动画队列
};

#endif // CAMERA_ACTIONS_H
