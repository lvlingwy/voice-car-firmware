#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include <cstdint>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include "config.h"
#include "device_state.h"

// 一步动作：左右轮占空比 (-MOTOR_MAX_DUTY ~ +MOTOR_MAX_DUTY) + 持续时间(ms)
// 正数为前进方向，负数为后退方向，0 为停止
struct MotionStep {
    int left;
    int right;
    uint32_t duration_ms;
};

// 一段动作脚本（最多 24 步，用于情绪/唤醒/跳舞序列）
struct MotionScript {
    MotionStep steps[24];
    int count;
};

// 桌面双轮机器人电机控制器（单例）
// - 底层：4 路 5kHz LEDC PWM 驱动 TC1508A 双 H 桥 + 两个 N20 减速电机（差速转向）。
//         TC1508A 逻辑兼容 L9110S：交叉电平决定正反转，PWM 占空比调速；
//         占空比已在驱动层限幅到 MOTOR_MAX_DUTY，保护 5V 电机不超压（见 config.h）。
// - 上层：独立 FreeRTOS 任务播放动作脚本，MCP 回调只投递脚本立即返回，
//         不阻塞 WebSocket 语音通信线程（情绪动作流畅的关键，优于阻塞式方案）
// - 拟人联动：独立任务轮询对话状态，在 listening/speaking/connecting 边沿
//         触发小幅动作（说话前倾/聆听摆动/思考轻晃），外部动作执行时自动抑制
class MotorController {
public:
    static MotorController& GetInstance();

    void Initialize();

    // 直接设置左右轮占空比，范围 -MOTOR_MAX_DUTY ~ +MOTOR_MAX_DUTY
    void SetWheels(int left_duty, int right_duty);

    // 立即停车（两轮 H 桥全部断开，并清空未播放的动作队列）
    void Stop();

    // 投递一段动作脚本到播放队列（非阻塞）。返回 false 表示队列满。
    bool PlayScript(const MotionScript& script);

    // 单条动作便捷接口
    void Move(int left_duty, int right_duty, uint32_t duration_ms);

    // 手机摇杆连续差速：清旧脚本、屏蔽状态联动、直接写 PWM；
    // 需持续在 700ms 内重复调用，否则 PlayTask/看门狗会收回控制权。
    void Drive(int left_duty, int right_duty);
    void DriveStop();   // 结束摇杆控制：停车并恢复对话状态联动

    // ---- 情绪/状态动画（动作脚本，非阻塞播放）----
    void WakeUpStep();  // 唤醒小步：前进一小步 → 停 → 退回原位（与双臂平举同步）
    void WakeUp();      // 唤醒：前后试探 + 原地转圈
    void Happy();       // 开心：轻快扭动
    void Sad();         // 悲伤：缓慢后退
    void Angry();       // 生气：快速冲撞
    void Curious();     // 好奇：左右张望
    void Love();        // 亲昵：缓慢靠近+轻摇
    void Shy();         // 害羞：向后退缩
    void Dance();       // 跳舞：多段动作序列
    void Emotion(const char* name);  // 按名称分发动画

    // ---- 对话状态拟人联动 ----
    // 开启/关闭（默认开启）。关闭后仅保留 MCP 主动动作。
    void SetStateReaction(bool enabled) {
        reaction_enabled_ = enabled;
        if (!enabled) last_state_ = kDeviceStateUnknown;  // 关闭时清边沿，避免重开误触发唤醒动作
    }
    bool IsStateReactionEnabled() const { return reaction_enabled_; }

    // 状态边沿回调：由板卡层注入，把 listening/speaking/connecting/idle
    // 转成摄像头从机的头/臂动画。仅在反应联动开启且非抑制期时触发。
    using StateAnimationCallback = void (*)(DeviceState state);
    void SetStateAnimationCallback(StateAnimationCallback cb) { state_animation_callback_ = cb; }

    // 状态描述（供 self.car.status 工具返回）
    const char* Status() const;

    // 电机或主动动作抑制期是否仍在进行（电量采样据此避开动态压降）
    bool IsActive() const;

private:
    MotorController();
    ~MotorController();

    void InitPwmChannel(ledc_channel_t channel, gpio_num_t pin);
    void WriteChannel(ledc_channel_t channel, uint32_t duty);  // 统一写占空比
    void StopHardware();                       // 停车、不动队列（播放任务内部用）
    void OnStateChanged(DeviceState state);    // 状态边沿 -> 微动作
    void SuppressStateReaction(uint32_t ms);   // 外部动作后暂时屏蔽联动
    static void PlayTask(void* arg);
    static void StateTask(void* arg);

    QueueHandle_t script_queue_;
    TaskHandle_t  player_task_;
    TaskHandle_t  state_task_;
    volatile bool moving_;
    volatile bool cancel_current_;        // Stop() 时中止当前脚本剩余步骤
    volatile bool reaction_enabled_;      // 拟人联动总开关
    StateAnimationCallback state_animation_callback_ = nullptr;  // 状态->头臂动画回调
    DeviceState   last_state_ = kDeviceStateUnknown; // 上次联动状态，用于识别 idle→唤醒边沿
    TickType_t    external_action_until_; // 外部动作抑制截止 tick
    TickType_t    manual_drive_until_ = 0;// 手机摇杆接管截止 tick（期间脚本不覆盖 PWM）
};

#endif // MOTOR_CONTROLLER_H
