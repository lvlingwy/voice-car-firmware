#ifndef ARM_SERVO_H
#define ARM_SERVO_H

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <atomic>

// 主控本地双臂 SG90 驱动（2026-12-31 从 ESP32-CAM 从机迁移）
//   GPIO17 = 左臂, GPIO18 = 右臂, LEDC_TIMER_1 / CHANNEL_4 / CHANNEL_5 / 50Hz / 13bit
//   与电机（LEDC_TIMER_0 / CH0~3）完全隔离。
//
// 角度语义（对外统一为「抬举角」）：
//   20 = 自然下垂 / 90 = 水平前平举（物理中位）/ 160 = 高举，限幅 20~160。
//   左臂机械安装方向相反，仅在 SetDuty() 内做一次镜像：左舵机 = 180 - 抬举角，
//   右舵机 = 抬举角。主控其余代码只传抬举角，绝不可再做 180-angle。
//
// 所有姿态/动画命令通过队列交给 20ms 周期的专用任务执行，
// 调用方（含 2KB 栈的 motor_state / speech_arm 任务）无需执行任何阻塞操作。
class ArmServo {
public:
    static ArmServo& GetInstance();

    void Initialize();

    // 设置双臂目标抬举角，-1 = 该手保持不变；会清掉正在播放的动画（手动接管）
    void SetPose(int left_lift, int right_lift);

    // 播放具名动画（dance/happy/love/curious/angry/shy/sad/wakeup/center 等），
    // 与 MotorController 的底盘脚本时长逐帧对齐；非阻塞入队。
    bool PlayAnimation(const char* name);

    // 立即恢复双臂下垂（清空动画与队列）
    void Center();

    int  LeftLift() const  { return left_lift_.load(); }
    int  RightLift() const { return right_lift_.load(); }

    static int ClampLift(int a);

private:
    ArmServo() = default;
    ArmServo(const ArmServo&) = delete;
    ArmServo& operator=(const ArmServo&) = delete;

    struct Command {
        uint8_t kind;          // 0=姿态, 1=动画
        int16_t left;          // 抬举角 -1=保持，范围 20~160（int8_t 会令 160 溢出为 -96）
        int16_t right;
        char    name[24];
    };

    static void Task(void* arg);
    static void QueueCommand(QueueHandle_t q, const Command& cmd);
    void SetDuty(int left_servo_deg, int right_servo_deg);

    QueueHandle_t cmd_queue_ = nullptr;
    std::atomic<int> left_lift_{20};
    std::atomic<int> right_lift_{20};
    bool initialized_ = false;
};

#endif // ARM_SERVO_H
