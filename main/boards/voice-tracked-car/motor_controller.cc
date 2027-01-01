#include "motor_controller.h"
#include "config.h"
#include "application.h"

#include <esp_log.h>
#include <algorithm>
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
      external_action_until_(0) {}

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

void MotorController::Initialize() {
    // LEDC 定时器：5kHz，10 位分辨率（与 qebabe 一致）
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_cfg.duty_resolution = MOTOR_PWM_RESOLUTION;
    timer_cfg.timer_num = LEDC_TIMER_0;
    timer_cfg.freq_hz = MOTOR_PWM_FREQ_HZ;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    // 4 路 PWM：LF/LB/RF/RB 分别对应 CH0~CH3
    InitPwmChannel(LEDC_CHANNEL_0, MOTOR_LF_GPIO);
    InitPwmChannel(LEDC_CHANNEL_1, MOTOR_LB_GPIO);
    InitPwmChannel(LEDC_CHANNEL_2, MOTOR_RF_GPIO);
    InitPwmChannel(LEDC_CHANNEL_3, MOTOR_RB_GPIO);
    Stop();

    script_queue_ = xQueueCreate(8, sizeof(MotionScript));
    xTaskCreate(PlayTask, "motor_play", 2048, nullptr, 5, &player_task_);
    // 对话状态联动任务：低优先级，仅轮询状态 + 投递微动作脚本
    xTaskCreate(StateTask, "motor_state", 2048, nullptr, 3, &state_task_);

    ESP_LOGI(TAG, "双轮电机就绪 LF=%d LB=%d RF=%d RB=%d (拟人联动=开)",
             MOTOR_LF_GPIO, MOTOR_LB_GPIO, MOTOR_RF_GPIO, MOTOR_RB_GPIO);
}

// L9110S 交叉电平：一个电机两根线，一根给 PWM，另一根拉低 => 正转；反之反转；都低 => 停止
static inline void DriveOne(ledc_channel_t fwd_ch, ledc_channel_t back_ch, int duty) {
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
}

void MotorController::SetWheels(int left_duty, int right_duty) {
    // 实机方向映射（2026-12-25 校正）：电机相对车身旋转 180° 安装，双轮同号占空比
    // 的实际行进方向与语义相反，而差速左右转方向正确。统一做 (-right, -left) 映射：
    //   forward(+,+) -> (-,-) 实际前进；backward(-,-) -> (+,+) 实际后退；
    //   left(-,+) -> (-,+) 保持左转；right(+,-) -> (+,-) 保持右转。
    int eff_left = -right_duty;
    int eff_right = -left_duty;
    int left_trimmed = eff_left * MOTOR_LEFT_TRIM_PCT / 100;
    DriveOne(LEDC_CHANNEL_0, LEDC_CHANNEL_1, left_trimmed);  // 左轮（GPIO14/21）
    DriveOne(LEDC_CHANNEL_2, LEDC_CHANNEL_3, eff_right);     // 右轮（GPIO12/13）
    moving_ = (left_duty != 0 || right_duty != 0);
}

void MotorController::StopHardware() {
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
    MotionScript script;
    script.count = 2;
    script.steps[0] = {left_duty, right_duty, duration_ms};
    script.steps[1] = {0, 0, 0};
    PlayScript(script);
}

void MotorController::PlayTask(void* arg) {
    // 静态任务函数：必须通过单例拿回实例再访问成员（与 StateTask 同款写法）
    auto& self = GetInstance();
    MotionScript script;
    while (true) {
        if (xQueueReceive(self.script_queue_, &script, portMAX_DELAY) == pdTRUE) {
            for (int i = 0; i < script.count; ++i) {
                if (self.cancel_current_) break;   // 被 Stop() 中止
                const auto& step = script.steps[i];
                self.SetWheels(step.left, step.right);
                if (step.duration_ms > 0) {
                    vTaskDelay(pdMS_TO_TICKS(step.duration_ms));
                }
            }
            if (!self.cancel_current_) {
                self.StopHardware();   // 脚本自然播完，只断 H 桥，不清队列
            }
        }
    }
}

void MotorController::SuppressStateReaction(uint32_t ms) {
    external_action_until_ = xTaskGetTickCount() + pdMS_TO_TICKS(ms);
}

// 对话状态 -> 联动编排
// 注册了板级回调后，轮子不再播状态微动作：唤醒小步/说话摆臂由板级错峰队列统一时序，
// 避免两个 SG90 与 N20 同瞬间起流导致中断看门狗复位 (TG1WDT_SYS_RST)。
void MotorController::OnStateChanged(DeviceState state) {
    if (state_animation_callback_ != nullptr) {
        state_animation_callback_(state);
        return;
    }
    int d = MOTOR_MAX_DUTY / 5;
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

        // 仍在外部动作抑制期内则跳过（有符号差值处理 tick 回绕）
        if ((int32_t)(xTaskGetTickCount() - self.external_action_until_) < 0) {
            continue;
        }
        self.OnStateChanged(cur);
    }
}

// ==================== 情绪/状态动画 ====================
// 用脚本描述，交给播放任务非阻塞执行。d=MOTOR_MAX_DUTY

void MotorController::WakeUp() {
    int d = MOTOR_MAX_DUTY;
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(d, d, 120); add(-d, -d, 120); add(d, d, 120); add(-d, -d, 120);  // 前后试探
    add(-d, d, 500); add(d, -d, 500);                                    // 左右张望
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Happy() {
    int d = MOTOR_MAX_DUTY;
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(d, d, 150); add(-d, -d, 120); add(d/2, d, 150); add(d, d/2, 150);
    add(-d, -d, 120); add(d, d, 150);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Sad() {
    int d = MOTOR_MAX_DUTY;
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(-d/2, -d/2, 400); add(0, 0, 200); add(-d/2, -d/2, 400);  // 缓慢后退
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Angry() {
    int d = MOTOR_MAX_DUTY;
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(d, d, 250); add(-d, -d, 180); add(d, d, 250); add(-d, -d, 180); add(d, d, 250);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Curious() {
    int d = MOTOR_MAX_DUTY;
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(-d/2, d/2, 350); add(0, 0, 200); add(d/2, -d/2, 350); add(0, 0, 200);
    add(-d/2, d/2, 350);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Love() {
    int d = MOTOR_MAX_DUTY;
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(d/3, d/3, 900); add(-d/4, d/4, 350); add(d/4, -d/4, 350); add(-d/4, d/4, 350);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Shy() {
    int d = MOTOR_MAX_DUTY;
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    add(-d/2, -d/2, 600); add(0, 0, 250); add(-d/3, -d/3, 450);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Dance() {
    int d = MOTOR_MAX_DUTY;
    MotionScript s; s.count = 0;
    auto add = [&](int L, int R, uint32_t ms){ if (s.count < 24) s.steps[s.count++] = {L, R, ms}; };
    // 8 步舞蹈：前进→左转→右转→后退→前进→左转→右转→收尾（对齐 qebabe 思路）
    add(d, d, 300);    add(-d, d, 350);  add(d, -d, 350);  add(-d, -d, 300);
    add(d, d, 300);    add(-d, d, 350);  add(d, -d, 350);  add(d/2, d/2, 200);
    add(0, 0, 0);
    PlayScript(s);
}

void MotorController::Emotion(const char* name) {
    // 情绪/跳舞是主动动作，屏蔽状态联动约 4 秒，避免被打断
    SuppressStateReaction(4000);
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
