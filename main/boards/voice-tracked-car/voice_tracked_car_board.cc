#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "led/single_led.h"
#include "assets/lang_config.h"
#include "motor_controller.h"
#include "arm_servo.h"
#include "network_camera.h"
#include "face_display.h"
#include "battery_monitor.h"
#include "settings.h"

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>

#define TAG "VoiceTrackedCar"

// ============================================================================
//  动作错峰调度器（避免电机与双臂舵机同瞬间起流触发 TG1WDT_SYS_RST）
//  所有自发/语音下发的电机与手臂指令统一经此队列；
//  跨域（电机 <-> 舵机）实际执行时刻至少错开 300ms，唤醒序列按时间轴串行播放。
// ============================================================================
static const int64_t kCrossStaggerUs = 300000;   // 跨域错峰 300ms
static const int64_t kMotorMinGapUs  = 120000;   // 电机指令最小间隔 120ms
static const int64_t kFarPastUs      = -1000000000000LL;

enum ActionKind : uint8_t { ACT_ARM = 0, ACT_MOTOR = 1 };
struct ActionItem {
    int64_t  due_us;
    uint32_t seq;          // 非 0 时用于作废被新指令打断的脚本序列
    uint8_t  kind;
    int      a, b;         // 手臂=抬举角(-1保持)，电机=左右占空比
    uint32_t duration_ms;  // 仅电机使用
};

static QueueHandle_t g_action_queue = nullptr;
static int64_t g_last_arm_due_us    = kFarPastUs;
static int64_t g_last_motor_due_us  = kFarPastUs;
static int64_t g_last_arm_exec_us   = kFarPastUs;
static int64_t g_last_motor_exec_us = kFarPastUs;
static std::atomic<uint32_t> g_action_seq{0};
static std::atomic<int64_t>  g_auto_until_us{0};        // 唤醒序列保护期，SpeechArmTask 不覆盖
static std::atomic<int64_t>  g_manual_hold_until_us{0}; // 手动 arm_action 保持期
static std::atomic<int>      g_speech_level{0};         // 播放音量包络 0~1000
static std::atomic<int64_t>  g_last_wakeup_us{kFarPastUs};
static DeviceState           g_last_arm_state = kDeviceStateUnknown;

static void SubmitAction(uint8_t kind, int a, int b, uint32_t duration_ms,
                         int64_t extra_delay_us = 0, uint32_t seq = 0) {
    if (g_action_queue == nullptr) return;
    int64_t now = esp_timer_get_time();
    int64_t due = now + extra_delay_us;
    // 仅对即时指令做提交侧预留；带显式时间轴的脚本（唤醒序列）靠自身间隔与执行侧错峰
    if (extra_delay_us == 0) {
        if (kind == ACT_ARM) {
            if (due - g_last_motor_due_us < kCrossStaggerUs)
                due = g_last_motor_due_us + kCrossStaggerUs;
            g_last_arm_due_us = due;
        } else {
            if (due - g_last_arm_due_us < kCrossStaggerUs)
                due = g_last_arm_due_us + kCrossStaggerUs;
            if (due - g_last_motor_due_us < kMotorMinGapUs)
                due = g_last_motor_due_us + kMotorMinGapUs;
            g_last_motor_due_us = due;
        }
    }
    ActionItem item{due, seq, kind, a, b, duration_ms};
    if (xQueueSend(g_action_queue, &item, 0) != pdTRUE) {
        ActionItem dropped;
        if (xQueueReceive(g_action_queue, &dropped, 0) == pdTRUE) {
            xQueueSend(g_action_queue, &item, 0);
        }
    }
}

static void ActionArbiterTask(void* arg) {
    (void)arg;
    ActionItem item;
    while (xQueueReceive(g_action_queue, &item, portMAX_DELAY) == pdTRUE) {
        int64_t wait_until = item.due_us;
        // 执行侧兜底：无论提交顺序如何，电机与舵机实际起流必须错开 300ms
        int64_t other_exec = (item.kind == ACT_ARM) ? g_last_motor_exec_us : g_last_arm_exec_us;
        if (wait_until - other_exec < kCrossStaggerUs)
            wait_until = other_exec + kCrossStaggerUs;
        int64_t now = esp_timer_get_time();
        if (wait_until > now) {
            uint32_t ms = (uint32_t)((wait_until - now + 999) / 1000);
            TickType_t ticks = pdMS_TO_TICKS(ms);
            vTaskDelay(ticks > 0 ? ticks : 1);
        }
        if (item.seq != 0 && item.seq != g_action_seq.load()) continue;
        int64_t start_us = esp_timer_get_time();
        if (item.kind == ACT_ARM) {
            g_last_arm_exec_us = start_us;
            ESP_LOGI(TAG, "StaggerArm: left=%d right=%d wait=%ldms",
                     item.a, item.b, (long)((start_us - now) / 1000));
            ArmServo::GetInstance().SetPose(item.a, item.b);
        } else {
            g_last_motor_exec_us = start_us;
            ESP_LOGW(TAG, "StaggerMotor: L=%d R=%d dur=%ums wait=%ldms",
                     item.a, item.b, (unsigned)item.duration_ms, (long)((start_us - now) / 1000));
            MotorController::GetInstance().Move(item.a, item.b, item.duration_ms);
        }
    }
}

// 轻量音量采集：只算 RMS，不阻塞/不改动 PCM，音频线程额外开销 <1%
class VoiceCarAudioCodec : public NoAudioCodecSimplex {
public:
    using NoAudioCodecSimplex::NoAudioCodecSimplex;
    void OutputData(std::vector<int16_t>& data) override {
        g_speech_level.store(CalcRms(data));
        NoAudioCodecSimplex::OutputData(data);
    }
private:
    static int CalcRms(const std::vector<int16_t>& data) {
        int64_t sum = 0;
        int n = 0;
        for (size_t i = 0; i < data.size(); i += 4) {
            int32_t v = data[i];
            sum += (int64_t)v * v;
            ++n;
        }
        int level = 0;
        if (n > 0) {
            double rms = std::sqrt((double)sum / n);
            level = (int)(rms * 1000.0 / 6000.0);
            if (level > 1000) level = 1000;
        }
        return level;
    }
};

// 说话时以 60° 为中心、双臂交替小幅上下摆动（40~80°，不超过平举 90°），幅度随音量包络。
// 唤醒序列与手动 arm_action 保护期内不覆盖；说话一结束立即双臂下垂 20/20，不保持举姿。
// 电机并发由 SubmitAction/ActionArbiter 的 300ms 跨域错峰保证，无需在任务内额外阻塞。
static void SpeechArmTask(void* arg) {
    (void)arg;
    float ema = 0.0f;
    int last_left = -1, last_right = -1;
    bool was_speaking = false;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(300));
        int64_t now_us = esp_timer_get_time();
        DeviceState st = Application::GetInstance().GetDeviceState();
        bool locked = (now_us < g_auto_until_us.load()) ||
                      (now_us < g_manual_hold_until_us.load()) ||
                      !MotorController::GetInstance().IsStateReactionEnabled();
        if (st == kDeviceStateSpeaking && !locked) {
            int raw = g_speech_level.exchange(0);
            ema = ema * 0.45f + (float)raw * 0.55f;
            int delta = (int)((ema - 120.0f) * 18.0f / 700.0f);
            if (delta < 6)  delta = 6;    // 中心 60°，轻声也保留可见小幅交替
            if (delta > 20) delta = 20;   // 最大 40~80°，绝不超过平举 90°
            bool flip = ((xTaskGetTickCount() / pdMS_TO_TICKS(800)) & 1) != 0;
            int left  = flip ? (60 - delta) : (60 + delta);
            int right = flip ? (60 + delta) : (60 - delta);
            if (abs(left - last_left) >= 5 || abs(right - last_right) >= 5) {
                SubmitAction(ACT_ARM, left, right, 0);
                last_left = left;
                last_right = right;
            }
            was_speaking = true;
        } else {
            g_speech_level.exchange(0);
            ema = 0.0f;
            last_left = last_right = -1;
            if (was_speaking && !locked) {
                // 说完话立即下垂，不一直举着
                SubmitAction(ACT_ARM, 20, 20, 0);
                was_speaking = false;
            }
        }
    }
}

// 唤醒/对话状态联动：从 idle 进入 listening/connecting 时播放欢迎序列
//   t+0ms    双臂平举 90,90
//   t+320ms  向前一小步 50% / 450ms
//   t+920ms  退回原位 -50% / 450ms，同时下发双臂下垂（错峰后约 t+1220ms 执行，即退回途中放下）
static void OnStateAnimation(DeviceState state) {
    int64_t now_us = esp_timer_get_time();
    bool from_idle = (g_last_arm_state == kDeviceStateIdle);
    g_last_arm_state = state;
    if (now_us < g_manual_hold_until_us.load()) return;
    switch (state) {
        case kDeviceStateConnecting:
        case kDeviceStateListening:
            if (from_idle && (now_us - g_last_wakeup_us.load()) > 3000000LL) {
                g_last_wakeup_us.store(now_us);
                g_auto_until_us.store(now_us + 2500000LL);
                uint32_t seq = ++g_action_seq;
                SubmitAction(ACT_ARM,   90,   90, 0,        0, seq);
                SubmitAction(ACT_MOTOR, 500, 500, 450, 320000, seq);
                SubmitAction(ACT_MOTOR, -500, -500, 450, 920000, seq);
                SubmitAction(ACT_ARM,   20,   20, 0, 920000, seq);
                ESP_LOGI(TAG, "WakeupSeq: 平举双手 -> 前进一小步 -> 退回途中放下双手(错峰300ms)");
            }
            break;
        case kDeviceStateIdle:
            g_auto_until_us.store(0);
            g_manual_hold_until_us.store(0);
            SubmitAction(ACT_ARM, 20, 20, 0, 0, ++g_action_seq);
            break;
        default: break;
    }
}

class VoiceTrackedCarBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t display_i2c_bus_;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;
    FaceDisplay* face_display_ = nullptr;   // 待机日期星期时间电量 + 全屏大脸表情
    Button boot_button_;
    Button touch_button_;
    Button volume_up_button_;
    Button volume_down_button_;
    NetworkCamera* network_camera_ = nullptr;

    void InitializeDisplayI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = { .enable_internal_pullup = 1 },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }

    void InitializeDisplay() {
        // SSD1315 与 SSD1306 寄存器兼容，复用 SSD1306 驱动
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .scl_speed_hz = 400 * 1000,
            .control_phase_bytes = 1,
            .dc_bit_offset = 6,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .on_color_trans_done = nullptr,
            .user_ctx = nullptr,
            .flags = { .dc_low_on_data = 0, .disable_control_phase = 0 },
        };
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &panel_io_));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;
        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;

        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        if (esp_lcd_panel_init(panel_) != ESP_OK) {
            ESP_LOGE(TAG, "OLED 初始化失败");
            display_ = new NoDisplay();
            return;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, false));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));
        face_display_ = new FaceDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                        DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        display_ = face_display_;
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
        touch_button_.OnPressDown([this]() { Application::GetInstance().StartListening(); });
        touch_button_.OnPressUp([this]() { Application::GetInstance().StopListening(); });
        // 长按触摸键（2 秒）：切换"大脸表情 / 文字"显示模式，掉电保存
        touch_button_.OnLongPress([this]() {
            if (face_display_ != nullptr) face_display_->ToggleFaceMode();
        });
        volume_up_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            auto volume = codec->output_volume() + 10;
            if (volume > 100) volume = 100;
            codec->SetOutputVolume(volume);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume));
        });
        volume_down_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            auto volume = codec->output_volume() - 10;
            if (volume < 0) volume = 0;
            codec->SetOutputVolume(volume);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume));
        });
    }

    // ========================================================================
    //  小车动作原语：把自然语言动作翻译成左右轮差速占空比
    // ========================================================================
    static int SpeedToDuty(int speed) {
        if (speed < 0) speed = 0;
        if (speed > 100) speed = 100;
        return MOTOR_MAX_DUTY * speed / 100;
    }

    // 基本移动：direction = forward/backward/left/right，speed 0~100，duration 毫秒
    static void BasicMove(const std::string& direction, int speed, uint32_t duration) {
        int d = SpeedToDuty(speed);
        int L = 0, R = 0;
        if (direction == "forward") {
            L = d;  R = d;              // 双轮同速前进
        } else if (direction == "backward") {
            L = -d; R = -d;             // 双轮同速后退
        } else if (direction == "left") {
            L = -d; R = d;              // 原地左转（两轮差速）
        } else if (direction == "right") {
            L = d;  R = -d;             // 原地右转
        } else {
            L = 0;  R = 0;
        }
        ESP_LOGW(TAG, "BasicMove: direction=%s speed=%d duration=%u -> L=%d R=%d",
                 direction.c_str(), speed, (unsigned)duration, L, R);
        SubmitAction(ACT_MOTOR, L, R, duration, 0, ++g_action_seq);
    }

    // 情绪动作：委托给电机控制器（内部非阻塞脚本播放）
    static void PlayEmotion(const std::string& emotion) {
        MotorController::GetInstance().Emotion(emotion.c_str());
    }

    // ========================================================================
    //  注册 MCP 工具（最新版要求：自定义工具放在板卡 InitializeTools 中）
    // ========================================================================
    void InitializeTools() {
        auto& mcp = McpServer::GetInstance();

        // ---- 阶段一：基础移动 ----
        mcp.AddTool(
            "self.car.move",
            "控制双轮机器人移动。direction: forward(前进)/backward(后退)/left(左转)/right(右转); "
            "speed: 0~100 的速度百分比; duration_ms: 持续时间(毫秒)，默认1000。"
            "用户说'往前开/后退/左转/右转/走快点/停一下'等移动指令时调用此工具。",
            PropertyList({
                Property("direction", kPropertyTypeString),
                Property("speed", kPropertyTypeInteger, 60, 0, 100),
                Property("duration_ms", kPropertyTypeInteger, 1000, 100, 10000),
            }),
            [](const PropertyList& p) -> ReturnValue {
                BasicMove(p["direction"].value<std::string>(),
                          p["speed"].value<int>(),
                          p["duration_ms"].value<int>());
                return true;
            });

        mcp.AddTool(
            "self.car.stop",
            "立即停止小车所有电机。用户说'停车/停下/停/别动了'时调用。",
            PropertyList(),
            [](const PropertyList& p) -> ReturnValue {
                ++g_action_seq;   // 作废排队中尚未执行的错峰/欢迎序列
                MotorController::GetInstance().Stop();
                return true;
            });

        mcp.AddTool(
            "self.car.status",
            "查询小车当前运动状态与电机信息。用户问'小车现在在什么状态/在动吗'时调用。",
            PropertyList(),
            [](const PropertyList& p) -> ReturnValue {
                auto& mc = MotorController::GetInstance();
                return std::string("{\"moving\":\"") + mc.Status()
                     + "\",\"state_reaction\":\"" + (mc.IsStateReactionEnabled() ? "on" : "off") + "\"}";
            });

        // ---- 拟人联动开关（对话时自动做小动作）----
        mcp.AddTool(
            "self.car.reaction",
            "开启或关闭小车的拟人联动动作（唤醒时平举双手并前后小步、说话时小幅交替摆臂、待机放下双臂）。"
            "enable=true 开启(默认)，false 关闭。用户说'开启拟人动作/别乱动/安静点/说话时动一动'时调用。",
            PropertyList({
                Property("enable", kPropertyTypeBoolean),
            }),
            [](const PropertyList& p) -> ReturnValue {
                bool enable = p["enable"].value<bool>();
                MotorController::GetInstance().SetStateReaction(enable);
                return enable;
            });

        // ---- 阶段二：情绪动作 ----
        mcp.AddTool(
            "self.car.emotion",
            "让双轮机器人用动作表达情绪/跳舞/打招呼。emotion 可选: happy(开心蹦跳)/"
            "sad(低落后退)/angry(生气冲撞)/curious(好奇张望)/love(亲昵靠近)/"
            "shy(害羞退缩)/dance(跳舞)/wakeup(唤醒打招呼:前后试探+左右张望)。"
            "当用户表达情绪(如'我好开心''我有点难过')、要求'跳舞/表演'，"
            "或被唤醒打招呼时，在合适语境主动调用此工具让机器人用动作回应。",
            PropertyList({
                Property("emotion", kPropertyTypeString),
            }),
            [](const PropertyList& p) -> ReturnValue {
                PlayEmotion(p["emotion"].value<std::string>());
                return true;
            });

        // ---- 摄像头地址配置（运行时改 IP，免重新编译固件）----
        mcp.AddTool(
            "self.car.set_camera_url",
            "设置摄像头从机的取图地址。url 形如 http://192.168.1.50/capture。"
            "用户说'更换摄像头地址/摄像头IP改成xxx'时调用。设置后立即生效并断电保存。",
            PropertyList({
                Property("url", kPropertyTypeString),
            }),
            [this](const PropertyList& p) -> ReturnValue {
                std::string url = p["url"].value<std::string>();
                if (url.empty() || url.find("http") != 0) {
                    return std::string("invalid url");
                }
                network_camera_->SetCaptureUrl(url);
                Settings settings("voice_car", true);
                settings.SetString("camera_url", url);
                return std::string("camera url set: ") + url;
            });

        // ---- 屏幕显示模式：大脸表情 / 文字 ----
        mcp.AddTool(
            "self.car.face_mode",
            "切换机器人屏幕的显示模式。face(默认): 待机显示日期+中文星期、时间+电量百分比，"
            "唤醒/对话时显示占满屏幕的大眼睛+嘴表情（右上角电量百分比，随聆听/说话/眨眼变化）；"
            "text: 始终显示文字状态和对话字幕。用户说'切换表情/显示表情/变回文字/显示字幕'时调用。"
            "也可以长按触摸键 2 秒切换。设置掉电保存。",
            PropertyList({ Property("mode", kPropertyTypeString), }),
            [this](const PropertyList& p) -> ReturnValue {
                std::string mode = p["mode"].value<std::string>();
                if (face_display_ == nullptr) return std::string("face display unavailable");
                if (mode == "face") { face_display_->SetFaceMode(true); return std::string("face mode on"); }
                if (mode == "text") { face_display_->SetFaceMode(false); return std::string("text mode on"); }
                if (mode == "toggle") {
                    face_display_->ToggleFaceMode();
                    return std::string(face_display_->IsFaceMode() ? "face mode on" : "text mode on");
                }
                return std::string("mode must be face/text/toggle");
            });

        // ---- 主控本地双臂 SG90 舵机（GPIO17 左臂 / GPIO18 右臂）----
        mcp.AddTool(
            "self.car.arm_action",
            "控制机器人双臂动作（主控板上的两个 SG90 舵机）。left/right 为「抬举角度」，范围 20~160："
            "20=自然下垂（放下该手）、90=水平前平举、160=高举（举起该手）。"
            "left 对应机器人的左手、right 对应机器人的右手（ArmServo 内部已做唯一一次镜像，直接填即可）。"
            "只动一只手时只传对应参数，另一只传 -1 表示保持原姿态不变（不要把另一只设成 20）："
            "用户说'举起左手'设 left=160,right=-1；'放下左手'设 left=20,right=-1；"
            "'举起右手'设 right=160,left=-1；'放下右手'设 right=20,left=-1；"
            "'举起两只手'设 left=160,right=160；'放下两只手'设 left=20,right=20。"
            "执行后双臂会一直保持这个姿态不动，直到下一次手臂指令。",
            PropertyList({
                Property("left", kPropertyTypeInteger, -1, -1, 160),
                Property("right", kPropertyTypeInteger, -1, -1, 160),
            }),
            [](const PropertyList& p) -> ReturnValue {
                // ArmServo::SetDuty 内部已做唯一一次左臂镜像（180-a），这里直接传抬举角
                int left = p["left"].value<int>();
                int right = p["right"].value<int>();
                ESP_LOGI(TAG, "ArmAction: left=%d right=%d", left, right);
                int64_t now_us = esp_timer_get_time();
                g_manual_hold_until_us.store(now_us + 5000000LL);  // 手动姿态保护 5s，期间不被摆臂/唤醒覆盖
                g_auto_until_us.store(0);
                SubmitAction(ACT_ARM, left, right, 0, 0, ++g_action_seq);
                return std::string("arms moved and held");
            });

        ESP_LOGI(TAG, "小车 MCP 工具已注册 (move/stop/status/reaction/emotion/set_camera_url/face_mode/arm_action)；屏幕=待机日期星期时间电量/唤醒大脸，双臂=主控 GPIO17/18，动作错峰300ms + 唤醒欢迎序列 + 说话摆臂");
    }

public:
    VoiceTrackedCarBoard()
        : boot_button_(BOOT_BUTTON_GPIO),
          touch_button_(TOUCH_BUTTON_GPIO),
          volume_up_button_(VOLUME_UP_BUTTON_GPIO),
          volume_down_button_(VOLUME_DOWN_BUTTON_GPIO) {
        InitializeDisplayI2c();
        InitializeDisplay();
        InitializeButtons();
        MotorController::GetInstance().Initialize();
        ArmServo::GetInstance().Initialize();
        BatteryMonitor::GetInstance().Initialize();

        // 动作错峰队列 + 说话摆臂任务（优先级 2/1，均阻塞让出 CPU）
        if (g_action_queue == nullptr) {
            g_action_queue = xQueueCreate(16, sizeof(ActionItem));
            xTaskCreate(ActionArbiterTask, "action_arbiter", 3072, nullptr, 2, nullptr);
            xTaskCreate(SpeechArmTask, "speech_arm", 3072, nullptr, 1, nullptr);
        }
        MotorController::GetInstance().SetStateAnimationCallback(OnStateAnimation);

        // 网络摄像头：URL 存在 NVS，默认取 config.h 的宏；可通过语音工具运行时改，免重编译
        {
            Settings settings("voice_car", false);
            std::string url = settings.GetString("camera_url", NETWORK_CAMERA_URL);
            network_camera_ = new NetworkCamera(url);
            ESP_LOGI(TAG, "网络摄像头已配置: %s", url.c_str());
        }
        InitializeTools();
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static VoiceCarAudioCodec audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    // 返回网络摄像头对象 -> 小智会自动注册 self.camera.take_photo 工具
    virtual Camera* GetCamera() override {
        return network_camera_;
    }
};

DECLARE_BOARD(VoiceTrackedCarBoard);
