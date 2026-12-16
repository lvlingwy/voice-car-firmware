#ifndef CAMERA_ACTIONS_H
#define CAMERA_ACTIONS_H

#include <string>

// 摄像头从机动作客户端：把头部/手臂舵机、补光灯的指令通过局域网 HTTP 发给 ESP32-CAM 从机。
//
// 从机固件（CameraServoSlave.ino）暴露：
//   GET /action?head=&left=&right=&led=
// 本类负责从 NETWORK_CAMERA_URL（形如 http://192.168.1.50/capture）派生出主机地址，
// 再拼接 /action 路径。舵机角度语义：0~180，90 为中位（具体机械装配由用户定义）。
//
// 设计要点：
//  - HTTP GET 是短请求（局域网通常 <100ms），且从机 HTTP 处理函数只改目标角度立即返回，
//    不会阻塞；因此这里用同步调用即可，MCP 回调直接返回结果给大模型。
//  - 超时用 3s，与 NetworkCamera 保持一致；失败返回 false，由上层转成友好提示。
class CameraActions {
public:
    // capture_url: 取图地址 http://host/capture，用于派生主机
    explicit CameraActions(const std::string& capture_url);

    // 更新主机地址（当 set_camera_url 改变摄像头 IP 时同步调用）
    void SetCaptureUrl(const std::string& capture_url);

    // 发送动作。每个参数：
    //   head/left/right: 0~180 的角度；传 -1 表示该通道不变（不写入 URL）
    //   led: 0 关 / 1 开；传 -1 表示不变
    // 返回 true 表示从机返回 2xx。
    bool Send(int head = -1, int left = -1, int right = -1, int led = -1);

    // 预设姿态（拟人联动用）
    bool Center();      // 头部居中、双臂回中位
    bool Greet();       // 打招呼：双臂张开、头部居中
    bool LookLeft();    // 头部左转张望
    bool LookRight();   // 头部右转张望
    bool Celebrate();   // 开心：双臂上举

    // 播放从机内置的具名动作序列（一条 HTTP 请求，从机本地按时轴逐帧播放）。
    // name 可选: dance/happy/love/curious/angry/shy/sad/wakeup/listen/speak/think/center
    // 与底盘脚本时长对齐，实现轮子+头+双臂联动。返回 true 表示从机已接受。
    bool PlayAnimation(const char* name);

    const std::string& ActionUrl() const { return action_url_; }

    static int ClampAngle(int a);

private:
    std::string action_url_;   // 例如 http://192.168.1.50/action

    static std::string DeriveActionUrl(const std::string& capture_url);
    bool GetWithParams(const std::string& query);
};

#endif // CAMERA_ACTIONS_H
