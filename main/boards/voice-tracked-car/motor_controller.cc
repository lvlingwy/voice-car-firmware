#include "motor_controller.h"
#include "config.h"
#include "application.h"

#include <esp_log.h>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#define TAG "MotorCtrl"

MotorController& MotorController::GetInstance() {
    static MotorController instance;
    return instance;
}

MotorController::MotorController()
    : script_queue_(nullptr), player_task_(nullptr), state_task_(nullptr),
      moving_(false), cancel_current_(false), reaction_enabled_(true),
      external_action_until_(0), manual_drive_until_(0) {
}

MotorController::~MotorController() {}

void MotorController::InitPwmChannel(ledc_channel_t channel, gpio_num_t pin) {
    ledc_channel_config_t ch_cfg = {};
    ch_cfg.gpio_num = pin;
    ch_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    ch_cfg.channel = channel;
    ch_cfg.intr_type = LEDC_INTR_DISABLE;
    ch_cfg.timer_sel = LEDC_TIMER_0;
    ch_cfg.duty = 0;
    ch_cfg.hpoint = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
}

void MotorController::WriteChannel(ledc_channel_t channel, uint32_t duty) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
}

void MotorController::Initialize() {
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_cfg.timer_num = LEDC_TIMER_0;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;
    // TC1508A 兼容 L9110S：5kHz / 10 位，交叉电平控制 N20 正反转
    timer_cfg.duty_resolution = MOTOR_PWM_RESOLUTION;
    timer_cfg.freq_hz = MOTOR_PWM_FREQ_HZ;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    InitPwmChannel(LEDC_CHANNEL_0, MOTOR_LF_GPIO);
    InitPwmChannel(LEDC_CHANNEL_1, MOTOR_LB_GPIO);
    InitPwmChannel(LEDC_CHANNEL_2, MOTOR_RF_GPIO);
    InitPwmChannel(LEDC_CHANNEL_3, MOTOR_RB_GPIO);
    Stop();

    script_queue_ = xQueueCreate(8, sizeof(MotionScript));
    xTaskCreate(PlayTask, "motor_play", 2048, nullptr, 5, &player_task_);
    // 对话状态联动任务：低优先级，仅轮询状态 + 投递微动作脚本。
    // 栈给到 4096 作为防御：状态边沿回调里不要再直接跑 HTTP 之类的重活，
    // 头/臂动画已改为入队交给 cam_anim 高栈任务执行（见 camera_actions）。
    xTaskCreate(StateTask, "motor_state", 4096, nullptr, 3, &state_task_);

    ESP_LOGI(TAG, "TC1508A 双轮 N20 就绪 LF=%d LB=%d RF=%d RB=%d 限幅=%d/1023 (拟人联动=开)",
             MOTOR_LF_GPIO, MOTOR_LB_GPIO, MOTOR_RF_GPIO, MOTOR_RB_GPIO, MOTOR_MAX_DUTY);
}

void MotorController::SetWheels(int left_duty, int right_duty) {
    // TC1508A 交叉电平：一根给 PWM、另一根拉低 => 正转；反之反转；都低 => 高阻停止。
    // 限幅在驱动层做死：无论上层脚本传什么值，占空比都不超过 MOTOR_MAX_DUTY(1000/1023)，
    // 5V 供电下等效约 4.89V，接近 N20 额定 5V 满速，留 2.2% 余量。
    auto drive_one = [](ledc_channel_t fwd_ch, ledc_channel_t back_ch, int duty) {
        duty = std::clamp(duty, -MOTOR_MAX_DUTY, MOTOR_MAX_DUTY);
        if (duty >= 0) {
            ledc_set_duty(LEDC_LOW_SPEED_MODE, fwd_ch, duty);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, fwd_ch);
            ledc_set_duty(LEDC_LOW_SPEED_MODE, back_ch, 0);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, back_ch);
        } else {
            ledc_set_duty(LEDC_LOW_SPEED_MODE, fwd_ch, 0);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, fwd_ch);
            ledc_set_duty(LEDC_LOW_SPEED_MODE, back_ch, -duty);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, back_ch);
        }
    };
    // 实机方向映射：电机相对车身旋转 180° 安装，双轮同号占空比的实际行进方向与语义相反，
    // 而差速左右转方向正确。统一做 (-right, -left) 映射后：
    //   forward(+,+) -> (-,-) 实际前进；backward(-,-) -> (+,+) 实际后退；
    //   left(-,+) -> (-,+) 保持左转；right(+,-) -> (+,-) 保持右转。
    // 放在驱动层，BasicMove / head_turn / 情绪脚本 / 对话状态联动全部自动一致。
    int eff_left = -right_duty;
    int eff_right = -left_duty;
    // 左轮机械略慢，按 MOTOR_LEFT_TRIM_PCT 补偿后再限幅（不突破 MOTOR_MAX_DUTY）
    int left_trimmed = eff_left * MOTOR_LEFT_TRIM_PCT / 100;
    drive_one(LEDC_CHANNEL_0, LEDC_CHANNEL_1, left_trimmed);  // 左轮
    drive_one(LEDC_CHANNEL_2, LEDC_CHANNEL_3, eff_right);     // 右轮
    moving_ = (left_duty != 0 || right_duty != 0);
}

void MotorController::StopHardware() {
    // TC1508A 输入全低 => 两路 H 桥高阻，电机自由停止（非刹车）
    ledc_channel_t chs[4] = {LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3};
    for (auto ch : chs) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
    }
    moving_ = false;
}

void MotorController::Stop() {
    // 增强：停车时清空未播放脚本 + 中止当前脚本剩余步骤，避免"喊停后又动一下"
    cancel_current_ = true;
    if (script_queue_ != nullptr) {
        xQueueReset(script_queue_);
    }
    StopHardware();
}

bool MotorController::PlayScript(const MotionScript& script) {
    if (script_queue_ == nullptr || script.count <= 0) return false;
    return xQueueSend(script_queue_, &script, pdMS_TO_TICKS(10)) == pdTRUE;
}

void MotorController::Move(int left_duty, int right_duty, uint32_t duration_ms) {
    // 外部主动动作：屏蔽拟人联动一段时间，防止状态边沿来抢动作
    SuppressStateReaction(duration_ms + 1500);
    cancel_current_ = false;
    // 新动作优先：清空尚未播放的旧脚本，避免连续转向指令在队列里排队造成"转两下不动"
    if (script_queue_ != nullptr) {
        xQueueReset(script_queue_);
    }
    MotionScript script;
    script.count = 2;
    script.steps[0] = {left_duty, right_duty, duration_ms};
    script.steps[1] = {0, 0, 0};
    PlayScript(script);
}

// 手机摇杆连续差速：清掉旧脚本，屏蔽状态联动 700ms，直接写 PWM。
// 与 Stop() 不同，不置 cancel_current_=true，避免后续情绪/舞蹈脚本被误中止。
void MotorController::Drive(int left_duty, int right_duty) {
    if (script_queue_ != nullptr) {
        xQueueReset(script_queue_);
    }
    manual_drive_until_ = xTaskGetTickCount() + pdMS_TO_TICKS(700);
    SuppressStateReaction(700);
    SetWheels(left_duty, right_duty);
}

void MotorController::DriveStop() {
    manual_drive_until_ = 0;
    StopHardware();
    SuppressStateReaction(0);    // 立即恢复对话状态联动
}

void MotorController::PlayTask(void* arg) {
    // 静态任务函数：必须通过单例拿回实例再访问成员（与 StateTask 同款写法）
    auto& self = GetInstance();
    MotionScript script;
    while (true) {
        if (xQueueReceive(self.script_queue_, &script, portMAX_DELAY) == pdTRUE) {
            for (int i = 0; i < script.count; ++i) {
                if (self.cancel_current_) break;   // 被 Stop() 中止
                if ((int32_t)(xTaskGetTickCount() - self.manual_drive_until_) < 0) break; // 手机摇杆接管
                const auto& step = script.steps[i];
                self.SetWheels(step.left, step.right);
                if (step.duration_ms > 0) {
                    vTaskDelay(pdMS_TO_TICKS(step.duration_ms));
                }
            }
            // 手机接管时不调 StopHardware()，否则会清掉摇杆刚写入的 PWM
            if (!self.cancel_current_ &&
                (int32_t)(xTaskGetTickCount() - self.manual_drive_until_) >= 0) {
                self.StopHardware();   // 脚本自然播完，只停车、不清队列
            }
        }
    }
}

void MotorController::SuppressStateReaction(uint32_t ms) {
    external_action_until_ = xTaskGetTickCount() + pdMS_TO_TICKS(ms);
}

// 对话状态 -> 底盘动作：唤醒瞬间走「前进一小步→退回」，其余状态保持轻微联动
void MotorController::OnStateChanged(DeviceState state) {
    // idle → connecting/listening/speaking 判定为一次唤醒：
    // connecting 仅约 100ms，StateTask 延后 500ms 后才回调，可能已跨到 listening 甚至 speaking，
    // 三者都算唤醒边沿，避免"唤醒没往前走"。
    bool wakeup_edge = (last_state_ == kDeviceStateIdle) &&
                       (state == kDeviceStateConnecting || state == kDeviceStateListening ||
                        state == kDeviceStateSpeaking);
    last_state_ = state;
#if !STATE_WHEEL_REACTIONS
    // 降载档：状态切换不驱动轮子（仅保留显式动作/情绪/转向）
    (void)wakeup_edge;
    if (state_animation_callback_ != nullptr) {
        state_animation_callback_(state);
    }
    return;
#else
    if (wakeup_edge) {
        WakeUpStep();
    } else {
        // 对话联动微动作幅度约 25%：比 16% 更有存在感，但仍远低于情绪主动作
        int d = MOTOR_MAX_DUTY / 4;
        MotionScript s; s.count = 0;
        auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
        switch (state) {
            case kDeviceStateListening:   // 聆听：温柔左右摆（尾巴/身体晃动感）
                add(-d, d, 220); add(d, -d, 220); add(0, 0, 0);
                break;
            case kDeviceStateSpeaking:    // 说话：前倾一下再回正
                add(d, d, 160); add(-d/2, -d/2, 140); add(0, 0, 0);
                break;
            case kDeviceStateConnecting:  // 思考/连接：轻微左右晃
                add(-d/2, d/2, 180); add(d/2, -d/2, 180); add(0, 0, 0);
                break;
            case kDeviceStateIdle:        // 空闲回正：轻稳停下
                add(0, 0, 0);
                break;
            default:                      // 配网/升级/激活等状态不联动
                return;
        }
        cancel_current_ = false;
        PlayScript(s);
    }

    // 同步驱动摄像头从机的头/臂动画（回调由板卡层注入）
    if (state_animation_callback_ != nullptr) {
        state_animation_callback_(state);
    }
#endif
}

// 轮询状态机：仅在状态变化边沿触发，且避开外部动作抑制期
void MotorController::StateTask(void* arg) {
    DeviceState last = kDeviceStateUnknown;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(150));
        auto& self = GetInstance();
        if (!self.reaction_enabled_) { last = kDeviceStateUnknown; continue; }

        DeviceState cur = Application::GetInstance().GetDeviceState();
        if (cur == last) continue;
        last = cur;

        // 错峰：唤醒瞬间 WiFi 建链 + 喇叭提示音 + 屏幕重绘同时起峰，弱电池容易被瞬时电流拉塌。
        // 延后 ~500ms 再让轮子开始摆动，把这部分电流峰值错到主峰之后；期间状态若又变了以最新为准。
        if (cur == kDeviceStateConnecting || cur == kDeviceStateListening ||
            cur == kDeviceStateSpeaking) {
            vTaskDelay(pdMS_TO_TICKS(500));
            cur = Application::GetInstance().GetDeviceState();
            last = cur;
        }

        // 仍在外部动作抑制期内则跳过（有符号差值处理 tick 回绕）
        if ((int32_t)(xTaskGetTickCount() - self.external_action_until_) < 0) {
            continue;
        }
        self.OnStateChanged(cur);
    }
}

// ==================== 情绪/状态动画 ====================
// 用脚本描述，交给播放任务非阻塞执行。d=MOTOR_MAX_DUTY
// 2026-12-28：按用户实测定标（50% 占空比 7.2s≈360° → 约 50°/s），
// dance 旋转提到 80% 占空比 ≈ 80°/s，实现 360°/4.5s、90°/1.125s；
// 11 段底盘脚本与从机 F_DANCE[] 11 帧严格对齐（合计 16100ms）。

void MotorController::WakeUpStep() {
    // 2026-12-28：原 55%/300ms 起步太轻，肉眼几乎看不出前进；提到 75%/650ms
    // （约 7~8cm 一步，与双臂平举同步），停 150ms 后原路退回，温柔但明显可见。
    int w = MOTOR_MAX_DUTY * 75 / 100;
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(w, w, 650);      // 往前一小步（与双臂平举同步）
    add(0, 0, 150);      // 稍停
    add(-w, -w, 650);    // 退回原位
    add(0, 0, 0);
    // 清掉状态切换前残留的微动作脚本，保证唤醒小步第一时间起跑
    if (script_queue_ != nullptr) {
        xQueueReset(script_queue_);
    }
    cancel_current_ = false;
    PlayScript(s);
}

void MotorController::WakeUp() {
    int e = MOTOR_MAX_DUTY * 50 / 100;  // 50% 温柔试探
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(e, e, 250); add(-e, -e, 250); add(e/2, e/2, 250); add(-e/2, -e/2, 250);  // 前后轻探
    add(-e/2, e/2, 400); add(e/2, -e/2, 400);                                    // 缓慢左右张望
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Happy() {
    int e = MOTOR_MAX_DUTY * 55 / 100;  // 55%
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(e/2, e/2, 400); add(-e/2, -e/2, 400);
    add(e, e/2, 400); add(e/2, e, 400);
    add(0, 0, 400);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Sad() {
    int e = MOTOR_MAX_DUTY * 45 / 100;  // 45% 缓慢后退
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(-e, -e, 400); add(0, 0, 200); add(-e, -e, 400);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Angry() {
    int e = MOTOR_MAX_DUTY * 60 / 100;  // 60%，收敛冲撞感
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(e, e, 350); add(-e/2, -e/2, 250); add(e, e, 350); add(-e/2, -e/2, 250);
    add(e/2, e/2, 500);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Curious() {
    int e = MOTOR_MAX_DUTY * 50 / 100;  // 50%
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(-e, e, 500); add(0, 0, 300); add(e, -e, 500); add(0, 0, 300);
    add(-e, e, 500); add(0, 0, 500);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Love() {
    int e = MOTOR_MAX_DUTY * 40 / 100;  // 40%
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(e, e, 1000); add(-e/2, e/2, 500); add(e/2, -e/2, 500);
    add(0, 0, 1000);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Shy() {
    int e = MOTOR_MAX_DUTY * 45 / 100;  // 45%
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(-e, -e, 600); add(0, 0, 250); add(-e/2, -e/2, 450);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Dance() {
    int e = MOTOR_MAX_DUTY * 80 / 100;  // 80% 差速 ≈ 80°/s：90°/1.125s、360°/4.5s
    int w = MOTOR_MAX_DUTY * 55 / 100;  // 55% 前进一步 / 后退一步
    MotionScript s_step; s_step.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s_step.count < 24) s_step.steps[s_step.count++] = {L, R, ms}; };
    // 用户定制 11 段（合计 16100ms），与从机 F_DANCE[] 11 帧逐帧对齐
    add(-e,  e, 1125);  // ① 左臂高举、右臂平举，向左转 90°
    add( e, -e, 1125);  // ② 双臂放下，向右转 90° 回位
    add( e, -e, 1125);  // ③ 右臂高举、左臂平举，向右转 90°
    add(-e,  e, 1125);  // ④ 向左转 90° 归位
    add(-e,  e, 4500);  // ⑤ 平举双臂，向左转 360°
    add( e, -e, 4500);  // ⑥ 高举双臂，向右转 360°
    add( 0,  0,  400);  // ⑦ 放下双臂
    add( w,  w,  600);  // ⑧ 往前走一步
    add( 0,  0,  500);  // ⑨ 平举双手
    add( 0,  0,  500);  // ⑩ 放下双手
    add(-w, -w,  600);  // ⑪ 往后退一步，结束
    add( 0,  0,    0);
    PlayScript(s_step);
}

void MotorController::Emotion(const char* name) {
    // 情绪/跳舞是主动动作，屏蔽状态联动（满 17s，覆盖 16.1s 舞蹈，避免说话态抢走双臂动画）
    SuppressStateReaction(17000);
    cancel_current_ = false;
    if (strcmp(name, "happy") == 0)        Happy();
    else if (strcmp(name, "sad") == 0)     Sad();
    else if (strcmp(name, "angry") == 0)   Angry();
    else if (strcmp(name, "curious") == 0) Curious();
    else if (strcmp(name, "love") == 0)    Love();
    else if (strcmp(name, "shy") == 0)     Shy();
    else if (strcmp(name, "dance") == 0)   Dance();
    else if (strcmp(name, "wakeup") == 0)  WakeUp();
    else Dance();
}

const char* MotorController::Status() const {
    return moving_ ? "moving" : "stopped";
}

bool MotorController::IsActive() const {
    return moving_ || (int32_t)(xTaskGetTickCount() - external_action_until_) < 0;
}
