#include "arm_servo.h"
#include "config.h"

#include <driver/ledc.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <strings.h>

#define TAG "ArmServo"

// LEDC 50Hz / 13bit：周期 20000us，每级约 2.44us（约 0.11°），SG90 平滑无抖
static const uint32_t kPwmPeriodUs = 20000;
static const uint32_t kPwmMaxDuty  = 8192;   // 2^13

// 动画帧：{左臂抬举角, 右臂抬举角, 本帧持续毫秒}
// 从 ESP32-CAM 从机 F_DANCE[] 等表完整搬迁，帧时长与 motor_controller.cc 底盘脚本一一对齐。
struct ArmAnimFrame { uint8_t left, right; uint16_t ms; };
struct ArmAnimSeq   { const char* name; uint8_t count; const ArmAnimFrame* frames; };

static const ArmAnimFrame F_DANCE[] = {
    { 160,  90, 1125 }, // ① 左臂高举、右臂平举，向左转 90°
    {  20,  20, 1125 }, // ② 双臂放下，向右转 90° 回位
    {  90, 160, 1125 }, // ③ 右臂高举、左臂平举，向右转 90°
    {  90, 160, 1125 }, // ④ 保持姿态，向左转 90° 归位
    {  90,  90, 4500 }, // ⑤ 平举双臂，向左转 360°（4.5s）
    { 160, 160, 4500 }, // ⑥ 高举双臂，向右转 360°（4.5s）
    {  20,  20,  400 }, // ⑦ 放下双臂
    {  20,  20,  600 }, // ⑧ 往前走一步
    {  90,  90,  500 }, // ⑨ 平举双手
    {  20,  20,  500 }, // ⑩ 放下双手
    {  20,  20,  600 }, // ⑪ 往后退一步，结束舞蹈（合计 16100ms）
};
static const ArmAnimFrame F_HAPPY[] = {
    {  20,  20, 400 }, {  75,  75, 400 }, { 155,  85, 400 },
    {  85, 155, 400 }, {  50,  50, 400 },
};
static const ArmAnimFrame F_LOVE[] = {
    {  50,  50, 1000 }, {  90,  90, 500 }, {  90,  90, 500 }, {  20,  20, 1000 },
};
static const ArmAnimFrame F_CURIOUS[] = {
    { 150,  20, 500 }, {  20,  20, 300 }, {  20, 150, 500 },
    {  20,  20, 300 }, { 150,  20, 500 }, {  20,  20, 500 },
};
static const ArmAnimFrame F_ANGRY[] = {
    { 135, 135, 350 }, {  45,  45, 250 }, { 135, 135, 350 },
    {  45,  45, 250 }, {  20,  20, 500 },
};
static const ArmAnimFrame F_SHY[] = {
    {  20,  20, 600 }, {  35,  35, 250 }, {  20,  20, 450 },
};
static const ArmAnimFrame F_SAD[] = {
    {  20,  20, 400 }, {  25,  25, 200 }, {  20,  20, 400 },
};
static const ArmAnimFrame F_WAKEUP[] = {
    {  20,  20, 250 }, {  90,  25, 250 }, {  25,  90, 250 },
    {  20,  20, 250 }, { 160, 160, 400 }, {  20,  20, 400 },
};
static const ArmAnimFrame F_CENTER[] = { { 20, 20, 150 } };

#define ARM_ANIM_COUNT(a) (uint8_t)(sizeof(a) / sizeof((a)[0]))
static const ArmAnimSeq kAnims[] = {
    { "dance",   ARM_ANIM_COUNT(F_DANCE),  F_DANCE  },
    { "happy",   ARM_ANIM_COUNT(F_HAPPY),  F_HAPPY  },
    { "love",    ARM_ANIM_COUNT(F_LOVE),   F_LOVE   },
    { "curious", ARM_ANIM_COUNT(F_CURIOUS),F_CURIOUS},
    { "angry",   ARM_ANIM_COUNT(F_ANGRY),  F_ANGRY  },
    { "shy",     ARM_ANIM_COUNT(F_SHY),    F_SHY    },
    { "sad",     ARM_ANIM_COUNT(F_SAD),    F_SAD    },
    { "wakeup",  ARM_ANIM_COUNT(F_WAKEUP), F_WAKEUP },
    { "listen",  ARM_ANIM_COUNT(F_CENTER), F_CENTER },
    { "speak",   ARM_ANIM_COUNT(F_CENTER), F_CENTER },
    { "think",   ARM_ANIM_COUNT(F_CENTER), F_CENTER },
    { "center",  ARM_ANIM_COUNT(F_CENTER), F_CENTER },
};
static const int kAnimCount = (int)(sizeof(kAnims) / sizeof(kAnims[0]));

static int FindAnim(const char* name) {
    if (name == nullptr) return -1;
    for (int i = 0; i < kAnimCount; ++i) {
        if (strcasecmp(kAnims[i].name, name) == 0) return i;
    }
    return -1;
}

static int ClampServoDeg(int deg) {
    return std::clamp(deg, ARM_SERVO_LIMIT_MIN, ARM_SERVO_LIMIT_MAX);
}

ArmServo& ArmServo::GetInstance() {
    static ArmServo instance;
    return instance;
}

int ArmServo::ClampLift(int a) {
    return std::clamp(a, 20, 160);
}

static uint32_t ServoDegToDuty(int deg) {
    // 500us -> 0°, 2400us -> 180°
    uint32_t us = ARM_SERVO_MIN_US +
                  (uint32_t)((float)deg * (ARM_SERVO_MAX_US - ARM_SERVO_MIN_US) / 180.0f);
    uint32_t duty = us * kPwmMaxDuty / kPwmPeriodUs;
    return std::min(duty, kPwmMaxDuty - 1);
}

void ArmServo::SetDuty(int left_servo_deg, int right_servo_deg) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ARM_SERVO_LEFT_CHANNEL,  ServoDegToDuty(left_servo_deg));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ARM_SERVO_LEFT_CHANNEL);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ARM_SERVO_RIGHT_CHANNEL, ServoDegToDuty(right_servo_deg));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ARM_SERVO_RIGHT_CHANNEL);
}

void ArmServo::Initialize() {
    if (initialized_) return;
    initialized_ = true;

    ledc_timer_config_t timer = {};
    timer.speed_mode      = LEDC_LOW_SPEED_MODE;
    timer.timer_num       = ARM_SERVO_TIMER;
    timer.duty_resolution = ARM_SERVO_RESOLUTION;
    timer.freq_hz         = ARM_SERVO_FREQ_HZ;
    timer.clk_cfg         = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    auto init_ch = [](ledc_channel_t channel, gpio_num_t pin) {
        ledc_channel_config_t ch = {};
        ch.gpio_num   = pin;
        ch.speed_mode = LEDC_LOW_SPEED_MODE;
        ch.channel    = channel;
        ch.timer_sel  = ARM_SERVO_TIMER;
        ch.duty       = 0;
        ch.hpoint     = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
    };
    init_ch(ARM_SERVO_LEFT_CHANNEL,  ARM_SERVO_LEFT_GPIO);
    init_ch(ARM_SERVO_RIGHT_CHANNEL, ARM_SERVO_RIGHT_GPIO);

    // 开机即双臂自然下垂（单次镜像：左 180-20=160，右 20）
    int start_left  = ClampServoDeg(180 - ClampLift(20));
    int start_right = ClampServoDeg(ClampLift(20));
    SetDuty(start_left, start_right);

    cmd_queue_ = xQueueCreate(8, sizeof(Command));
    if (cmd_queue_ == nullptr) {
        ESP_LOGE(TAG, "舵机命令队列创建失败");
        return;
    }
    // 优先级 1：低于 opus_codec/显示(2)、motor_state(3)、audio_output(4)，
    // 绝不抢占音频与显示任务；舵机 20ms 步进对调度延迟不敏感。
    xTaskCreate(Task, "arm_servo", 3072, this, 1, nullptr);
    ESP_LOGI(TAG, "本地双臂舵机就绪: L=GPIO%d/R=GPIO%d, timer=%d, 50Hz, 开机下垂",
             (int)ARM_SERVO_LEFT_GPIO, (int)ARM_SERVO_RIGHT_GPIO, (int)ARM_SERVO_TIMER);
}

void ArmServo::QueueCommand(QueueHandle_t q, const Command& cmd) {
    if (q == nullptr) return;
    if (xQueueSend(q, &cmd, 0) != pdTRUE) {
        Command dropped;
        if (xQueueReceive(q, &dropped, 0) == pdTRUE) {
            xQueueSend(q, &cmd, 0);
        }
    }
}

void ArmServo::SetPose(int left_lift, int right_lift) {
    Command cmd = {};
    cmd.kind  = 0;
    cmd.left  = (int16_t)(left_lift >= 0 ? ClampLift(left_lift) : -1);
    cmd.right = (int16_t)(right_lift >= 0 ? ClampLift(right_lift) : -1);
    QueueCommand(cmd_queue_, cmd);
}

bool ArmServo::PlayAnimation(const char* name) {
    if (FindAnim(name) < 0) return false;
    Command cmd = {};
    cmd.kind = 1;
    strncpy(cmd.name, name, sizeof(cmd.name) - 1);
    QueueCommand(cmd_queue_, cmd);
    return true;
}

void ArmServo::Center() {
    Command cmd = {};
    cmd.kind  = 0;
    cmd.left  = 20;
    cmd.right = 20;
    if (cmd_queue_ != nullptr) xQueueReset(cmd_queue_);
    QueueCommand(cmd_queue_, cmd);
}

void ArmServo::Task(void* arg) {
    auto* self = static_cast<ArmServo*>(arg);
    // 舵机角度（单次镜像后的物理角度）
    int left_servo  = ClampServoDeg(180 - 20);
    int right_servo = ClampServoDeg(20);
    int left_target  = left_servo;
    int right_target = right_servo;

    int anim_idx = -1;
    uint8_t anim_frame = 0;
    int64_t anim_frame_us = 0;
    int64_t last_step_us = esp_timer_get_time();

    auto set_lift_target = [&](int l, int r) {
        if (l >= 0) left_target  = ClampServoDeg(180 - ClampLift(l));
        if (r >= 0) right_target = ClampServoDeg(ClampLift(r));
    };
    // 由物理舵机角反推抬举角，用于状态上报（左臂镜像）
    auto report_lift = [&]() {
        self->left_lift_.store(std::clamp(180 - left_servo, 20, 160));
        self->right_lift_.store(std::clamp(right_servo, 20, 160));
    };

    // 【关键】ESP-IDF 默认 CONFIG_FREERTOS_HZ=100（10ms/tick），
    // pdMS_TO_TICKS(5) == 0，vTaskDelay(0) 只做 taskYIELD 而不阻塞！
    // 原实现会忙等占满一个核，导致 IDLE0 无法喂狗（task_wdt）并饿死
    // 低优先级的 OLED 刷新与 opus_codec 解码。改为阻塞等队列至少 1 tick，
    // 有命令立即唤醒、空闲时完全让出 CPU。
    const TickType_t wait_ticks = pdMS_TO_TICKS(10) > 0 ? pdMS_TO_TICKS(10) : 1;
    while (true) {
        Command cmd;
        bool has_cmd = (xQueueReceive(self->cmd_queue_, &cmd, wait_ticks) == pdTRUE);
        while (has_cmd) {
            if (cmd.kind == 0) {
                anim_idx = -1;                 // 手动姿态立即取消动画
                ESP_LOGI(TAG, "ArmPose: left=%d right=%d", cmd.left, cmd.right);
                set_lift_target(cmd.left, cmd.right);
            } else {
                int idx = FindAnim(cmd.name);
                if (idx >= 0) {
                    anim_idx = idx;
                    anim_frame = 0;
                    anim_frame_us = esp_timer_get_time();
                    const auto& f = kAnims[idx].frames[0];
                    set_lift_target(f.left, f.right);
                }
            }
            has_cmd = (xQueueReceive(self->cmd_queue_, &cmd, 0) == pdTRUE);
        }

        int64_t now = esp_timer_get_time();
        // 动画帧推进：一次播放，结束后双臂回到下垂并保持
        if (anim_idx >= 0 && (now - anim_frame_us) >= (int64_t)kAnims[anim_idx].frames[anim_frame].ms * 1000LL) {
            anim_frame_us = now;
            anim_frame++;
            if (anim_frame >= kAnims[anim_idx].count) {
                anim_idx = -1;
                set_lift_target(20, 20);
            } else {
                const auto& f = kAnims[anim_idx].frames[anim_frame];
                set_lift_target(f.left, f.right);
            }
        }

        // 平滑追踪：普通姿态 20ms/4°(200°/s)，动画 20ms/5°(250°/s)
        if (now - last_step_us >= (int64_t)ARM_SERVO_STEP_MS * 1000LL) {
            last_step_us = now;
            int step_deg = anim_idx >= 0 ? ARM_ANIM_STEP_DEG : ARM_SERVO_STEP_DEG;
            auto step = [step_deg](int cur, int tgt) {
                if (cur < tgt) return std::min(cur + step_deg, tgt);
                if (cur > tgt) return std::max(cur - step_deg, tgt);
                return cur;
            };
            int nl = step(left_servo,  left_target);
            int nr = step(right_servo, right_target);
            if (nl != left_servo || nr != right_servo) {
                left_servo = nl;
                right_servo = nr;
                self->SetDuty(left_servo, right_servo);
                report_lift();
            }
        }
        // 无需再 vTaskDelay：上方 xQueueReceive 已阻塞至少 1 tick
    }
}
