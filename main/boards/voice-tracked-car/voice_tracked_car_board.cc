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
#include "audio/codecs/no_audio_codec.h"
#include "motor_controller.h"
#include "network_camera.h"
#include "camera_actions.h"
#include "face_display.h"
#include "battery_monitor.h"
#include "arm_servo.h"
#include "settings.h"

#include <cstdio>
#include <cstdlib>
#include <atomic>
#include <cmath>
#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_heap_caps.h>
#include <esp_netif.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lwip/sockets.h>
#include <lwip/inet.h>

#include <cstdarg>
#include <cstdint>
#include <cstring>
#include <string>

#define TAG "VoiceTrackedCar"

// ============ 双臂状态联动 + 语调交叉摆臂 + 安静直接放下 ============
// 角度语义：抬举角 20=下垂 / 90=平举 / 160=高举（主控 ArmServo 内部做唯一一次左臂镜像，
//           其余代码绝不能再做 180-angle，否则左臂会被镜像两次）。
// 编排（2026-12-28 修订）：
//   待机 idle        -> 20,20 自然下垂
//   唤醒 idle→conn/listen -> 底盘前进一小步(75%/650ms)+退回，双臂平举 90,90
//   安静 listening   -> 无任何聆听手势；安静超过 1.5s 后一条 @20,20 连贯直接放下
//   聆听→说话 speaking -> 先双臂高举 140,140 亮相约 0.8s（收敛行程、降舵机噪音）
//   说话 speaking    -> 以平举 90 为中心、左右反相小幅交叉摆动（72~108°），幅度随音量包络，
//                       每 800ms 交换上下手，行程短、舵机噪音明显降低
//   手动 arm_action  -> g_manual_arm_hold 保持姿态，状态联动不覆盖，直到下一次指令或情绪动作
static CameraActions* g_state_anim_actions = nullptr;
static std::atomic<bool>      g_manual_arm_hold{false};
static std::atomic<int>       g_speech_level{0};        // 播放音量包络 0~1000
static std::atomic<TickType_t> g_arm_intro_until{0};    // 唤醒/高举亮相保护期，SpeechArmTask 不覆盖
static std::atomic<TickType_t> g_quiet_since{0};        // 安静起始时间
static std::atomic<int>       g_quiet_down_step{0};     // 0=尚未放下，1=已发过一次性放下命令
static DeviceState            g_last_arm_state = kDeviceStateUnknown;

static void OnStateAnimation(DeviceState state) {
#if !STATE_ARM_ANIMATIONS
    (void)state;
    return;
#else
    if (g_state_anim_actions == nullptr) return;
    if (g_manual_arm_hold.load()) { g_last_arm_state = state; return; }
    bool from_idle = (g_last_arm_state == kDeviceStateIdle);
    g_last_arm_state = state;
    TickType_t now = xTaskGetTickCount();
    switch (state) {
        case kDeviceStateConnecting:
        case kDeviceStateListening:
            if (from_idle) {
                // 唤醒瞬间：底盘走 WakeUpStep()（前一小步再退回），双臂平举
                g_state_anim_actions->QueueArmPose(90, 90);
                g_arm_intro_until.store(now + pdMS_TO_TICKS(1400));
                g_quiet_since.store(now);
                g_quiet_down_step.store(0);
            }
            break;
        case kDeviceStateSpeaking:
            // 聆听到说话：双臂高举亮相后由 SpeechArmTask 接手小幅交叉摆臂
            // 155->140：减少一次大行程往返，显著降低舵机噪音
            g_state_anim_actions->QueueArmPose(140, 140);
            g_arm_intro_until.store(now + pdMS_TO_TICKS(800));
            g_quiet_down_step.store(0);
            break;
        case kDeviceStateIdle:
            g_state_anim_actions->QueueArmPose(20, 20);
            g_arm_intro_until.store(0);
            g_quiet_down_step.store(0);
            break;
        default: break;  // 配网/升级/激活等不联动
    }
#endif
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
        for (size_t i = 0; i < data.size(); i += 4) {  // 每 4 个采样抽 1 个即可反映包络
            int32_t v = data[i];
            sum += (int64_t)v * v;
            ++n;
        }
        int level = 0;
        if (n > 0) {
            double rms = std::sqrt((double)sum / n);
            level = (int)(rms * 1000.0 / 6000.0);      // RMS 6000 -> 1000
            if (level > 1000) level = 1000;
        }
        return level;
    }
};

// 说话小幅交叉摆臂 + 安静一次性放下：300ms 一拍，所有 HTTP 都走专用低栈任务，不占音频线程
static void SpeechArmTask(void* arg) {
    (void)arg;
    float ema = 0.0f;
    int last_left = -1, last_right = -1;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(300));
#if STATE_ARM_ANIMATIONS
        if (g_manual_arm_hold.load() || g_state_anim_actions == nullptr ||
            MotorController::GetInstance().IsActive()) {   // 情绪/跳舞期间不抢本地动画
            ema = 0.0f;
            last_left = last_right = -1;
            continue;
        }
        DeviceState st = Application::GetInstance().GetDeviceState();
        TickType_t now = xTaskGetTickCount();

        if (st == kDeviceStateSpeaking) {
            if (now < g_arm_intro_until.load()) {   // 高举亮相期不覆盖
                last_left = last_right = -1;
                continue;
            }
            int raw = g_speech_level.exchange(0);
            ema = ema * 0.45f + (float)raw * 0.55f;
            // 以平举 90 为中心、左右反相：一上一下小幅交叉摆动，幅度随语调/音量变化
            // 行程收敛到 72~108°（原 48~132°），换向周期 600->800ms，大幅减少舵机噪音
            int delta = (int)((ema - 120.0f) * 22.0f / 700.0f);
            if (delta < 5)  delta = 5;    // 轻声也保留可见的小幅交叉
            if (delta > 18) delta = 18;   // 最大 72~108°，行程短、安静
            bool flip = ((now / pdMS_TO_TICKS(800)) & 1) != 0;
            int left  = flip ? (90 - delta) : (90 + delta);
            int right = flip ? (90 + delta) : (90 - delta);
            if (abs(left - last_left) >= 5 || abs(right - last_right) >= 5) {
                g_state_anim_actions->QueueArmPose(left, right);
                last_left = left;
                last_right = right;
            }
        } else if (st == kDeviceStateListening) {
            // 聆听状态不做任何手臂动作（不因麦克风声音抬臂、不分段晃臂）；
            // 仅在安静超过 1.5s 后发一条 20,20，由主控 ArmServo 200°/s 平滑追踪一次连贯放下。
            g_speech_level.exchange(0);
            if (now >= g_arm_intro_until.load() &&
                (now - g_quiet_since.load()) > pdMS_TO_TICKS(1500) &&
                g_quiet_down_step.load() == 0) {
                g_quiet_down_step.store(1);
                g_state_anim_actions->QueueArmPose(20, 20);
                last_left = last_right = 20;
            }
            ema = 0.0f;
        } else {
            ema = 0.0f;
            last_left = last_right = -1;
            g_quiet_down_step.store(0);
        }
#endif
    }
}

// ============ 小车状态上报给从机网页（2 秒一次，主控发起、从机零轮询） ============
static const char* DeviceStateCode(DeviceState st) {
    switch (st) {
        case kDeviceStateStarting:        return "starting";
        case kDeviceStateWifiConfiguring: return "wifi_config";
        case kDeviceStateIdle:            return "idle";
        case kDeviceStateConnecting:      return "connecting";
        case kDeviceStateListening:       return "listening";
        case kDeviceStateSpeaking:        return "speaking";
        case kDeviceStateUpgrading:       return "upgrading";
        case kDeviceStateActivating:      return "activating";
        default:                          return "other";
    }
}
// ============ 远端日志黑匣子（异步零阻塞）============
// 重要：esp_log_set_vprintf 回调可能在任意上下文（临界区/中断/lwIP 内部持锁）被调，
// 绝不能在其中调用 lwIP socket。否则会触发 INT_WDT / PANIC。
// 现在回调只做本地串口输出 + 极短临界区拷贝进环形缓冲；由独立低优先级任务每 150ms
// 批量 UDP 发 "L,<日志行>" 到边缘盒子 :8889，彻底消除日志钩子对中断/网络栈的影响。
static const size_t   REMOTE_LOG_RING_SIZE = 8192;
static char           g_log_ring[REMOTE_LOG_RING_SIZE];
static volatile size_t g_log_head = 0;      // 生产者写入位置
static volatile size_t g_log_tail = 0;      // 消费者读取位置
static portMUX_TYPE   g_log_mux = portMUX_INITIALIZER_UNLOCKED;
static int            g_remote_log_fd = -1;
static bool           g_remote_log_in_hook = false;
static vprintf_like_t g_orig_log_vprintf = nullptr;
static std::string    g_boot_reset_reason = "UNKNOWN";
static bool           g_boot_reason_reported = false;

static int RemoteLogVprintf(const char* fmt, va_list args) {
    int ret = (g_orig_log_vprintf != nullptr)
                  ? g_orig_log_vprintf(fmt, args)
                  : vprintf(fmt, args);
    if (g_remote_log_in_hook) {
        return ret;
    }
    g_remote_log_in_hook = true;
    char line[600];
    va_list args2;
    va_copy(args2, args);
    int n = vsnprintf(line, sizeof(line), fmt, args2);
    va_end(args2);
    if (n > 0) {
        if (n >= static_cast<int>(sizeof(line))) n = static_cast<int>(sizeof(line)) - 1;
        while (n > 0 && (line[n - 1] == '\n' || line[n - 1] == '\r')) {
            line[--n] = '\0';
        }
        char pkt[620];
        int plen = snprintf(pkt, sizeof(pkt), "L,%s\n", line);
        if (plen > 2 && plen < static_cast<int>(sizeof(pkt))) {
            portENTER_CRITICAL(&g_log_mux);
            size_t used = (g_log_head - g_log_tail) % REMOTE_LOG_RING_SIZE;
            if (REMOTE_LOG_RING_SIZE - used >= static_cast<size_t>(plen)) {
                for (int i = 0; i < plen; ++i) {
                    g_log_ring[(g_log_head + i) % REMOTE_LOG_RING_SIZE] = pkt[i];
                }
                g_log_head = (g_log_head + static_cast<size_t>(plen)) % REMOTE_LOG_RING_SIZE;
            }
            portEXIT_CRITICAL(&g_log_mux);
        }
    }
    g_remote_log_in_hook = false;
    return ret;
}

static void RemoteLogFlushTask(void* arg) {
    (void)arg;
    char batch[1300];
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(150));
        if (g_remote_log_fd < 0) continue;
        for (int pkt = 0; pkt < 12; ++pkt) {
            size_t len = 0;
            portENTER_CRITICAL(&g_log_mux);
            while (g_log_tail != g_log_head && len + 1 < sizeof(batch)) {
                char ch = g_log_ring[g_log_tail];
                g_log_tail = (g_log_tail + 1) % REMOTE_LOG_RING_SIZE;
                batch[len++] = ch;
                if (ch == '\n') break;
            }
            batch[len] = '\0';
            portEXIT_CRITICAL(&g_log_mux);
            if (len == 0) break;
            send(g_remote_log_fd, batch, len, MSG_DONTWAIT);
        }
    }
}

static void RemoteLogEnsureReady() {
    if (g_remote_log_fd >= 0) return;
    esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t ip_info;
    if (netif == nullptr ||
        esp_netif_get_ip_info(netif, &ip_info) != ESP_OK ||
        ip_info.ip.addr == 0) {
        return;
    }
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return;
    struct sockaddr_in dest;
    memset(&dest, 0, sizeof(dest));
    dest.sin_family = AF_INET;
    dest.sin_port = htons(VISION_BOX_UDP_PORT);
    dest.sin_addr.s_addr = inet_addr(VISION_BOX_HOST);
    if (connect(fd, reinterpret_cast<struct sockaddr*>(&dest), sizeof(dest)) != 0) {
        lwip_close(fd);
        return;
    }
    g_remote_log_fd = fd;
    // 降低 WiFi 发射峰值电流：11dBm（默认 20dBm 发射尖峰约 340mA+，
    // 共用 5V->3.3V 稳压时易把 3.3V 拉到 BROWNOUT 阈值以下）
    esp_wifi_set_max_tx_power(44);  // 单位 0.25dBm，44 = 11dBm
    xTaskCreate(RemoteLogFlushTask, "remote_log", 3072, nullptr, 2, nullptr);
    // 补报开机复位原因在独立任务上下文中发送，避免在日志回调里再发 UDP
    if (!g_boot_reason_reported) {
        g_boot_reason_reported = true;
        ESP_LOGW(TAG, "开机复位原因(补报): %s", g_boot_reset_reason.c_str());
    }
    ESP_LOGI(TAG, "远端日志黑匣子已启动(异步): %s:%d", VISION_BOX_HOST, VISION_BOX_UDP_PORT);
}

// 向边缘盒子请求视觉描述：主控不取图、不解码 JPEG，只发文本问题收文本回答。
// 盒子未配视觉 API 或暂时不可达时优雅降级，绝不影响唤醒与对话主链路。
static std::string VisionBoxAsk(const std::string& question) {
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        return "视觉服务暂时连不上";
    }

    struct sockaddr_in dest;
    memset(&dest, 0, sizeof(dest));
    dest.sin_family = AF_INET;
    dest.sin_port = htons(VISION_BOX_UDP_PORT);
    dest.sin_addr.s_addr = inet_addr(VISION_BOX_HOST);

    static std::atomic<uint32_t> qid{1};
    uint32_t id = qid.fetch_add(1);
    char qid_str[16];
    snprintf(qid_str, sizeof(qid_str), "%u", (unsigned int)id);

    // 清洗问题文本，防止逗号/换行破坏 "Q,<id>,<question>" 格式
    std::string q;
    q.reserve(question.size());
    for (char c : question) {
        q += (c == ',' || c == '\r' || c == '\n') ? ' ' : c;
    }
    if (q.size() > 400) q.resize(400);
    if (q.empty()) q = "描述一下当前画面";

    std::string packet = std::string("Q,") + qid_str + "," + q;
    if (sendto(sock, packet.data(), packet.size(), 0,
               reinterpret_cast<struct sockaddr*>(&dest), sizeof(dest)) < 0) {
        lwip_close(sock);
        return "视觉服务发送失败";
    }

    std::string answer;
    std::string prefix = std::string("A,") + qid_str + ",";
    int64_t deadline = esp_timer_get_time() + (int64_t)VISION_BOX_ASK_TIMEOUT_MS * 1000;
    char* buf = static_cast<char*>(malloc(1500));
    if (buf != nullptr) {
        while (esp_timer_get_time() < deadline) {
            int64_t remain_us = deadline - esp_timer_get_time();
            int wait_ms = static_cast<int>(remain_us / 1000);
            if (wait_ms > 200) wait_ms = 200;
            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(sock, &rfds);
            struct timeval tv;
            tv.tv_sec = wait_ms / 1000;
            tv.tv_usec = (wait_ms % 1000) * 1000;
            int r = select(sock + 1, &rfds, nullptr, nullptr, &tv);
            if (r <= 0) continue;
            int n = recv(sock, buf, 1499, 0);
            if (n <= 0) continue;
            buf[n] = '\0';
            std::string line(buf, n);
            if (line.compare(0, prefix.size(), prefix) == 0) {
                answer = line.substr(prefix.size());
                break;
            }
        }
        free(buf);
    }
    lwip_close(sock);
    if (answer.empty()) {
        return "我这边暂时没看清，稍等一下再问我吧";
    }
    ESP_LOGI(TAG, "边缘盒子视觉回答: %s", answer.c_str());
    return answer;
}

static void StateReportTask(void* arg) {
    (void)arg;
    uint32_t tick = 0;
    float last_bat_v = 0.0f;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        RemoteLogEnsureReady();
        auto& bat = BatteryMonitor::GetInstance();
        float cur_v = bat.GetVoltage();
        // 每 2 秒盯一次电压，出现明显下跌立刻记一条，用于定位 BROWNOUT 前瞬态
        if (last_bat_v > 0.0f && cur_v + 0.12f < last_bat_v) {
            ESP_LOGW(TAG, "BAT_DROP %.2fV -> %.2fV state=%s",
                     last_bat_v, cur_v,
                     DeviceStateCode(Application::GetInstance().GetDeviceState()));
        }
        last_bat_v = cur_v;
        // 每 4 秒一条心跳：用于判断死机前最后时刻软件是否仍在运行
        if ((++tick % 2 == 0) && g_remote_log_fd >= 0) {
            ESP_LOGI(TAG, "HEARTBEAT state=%s free_sram=%u bat=%.2fV",
                     DeviceStateCode(Application::GetInstance().GetDeviceState()),
                     static_cast<unsigned int>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                     cur_v);
        }
        // 状态上报改为每 4 秒一次，减半 WiFi TX 突发次数
        if (tick % 2 != 0) continue;
        if (g_state_anim_actions == nullptr || Board::GetInstance().GetNetwork() == nullptr) {
            continue;
        }
        g_state_anim_actions->ReportCarState(
            bat.GetLevel(), bat.IsCharging(),
            DeviceStateCode(Application::GetInstance().GetDeviceState()),
            MotorController::GetInstance().Status());
    }
}

class VoiceTrackedCarBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t display_i2c_bus_;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;
    FaceDisplay* face_display_ = nullptr;   // 大脸表情显示层（表情/文字可切换）
    Button boot_button_;
    Button touch_button_;
    Button volume_up_button_;
    Button volume_down_button_;
    NetworkCamera* network_camera_ = nullptr;
    CameraActions* camera_actions_ = nullptr;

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
            if (face_display_ != nullptr) {
                face_display_->ToggleFaceMode();
            }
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
        MotorController::GetInstance().Move(L, R, duration);
    }

    // 情绪动作：底盘脚本 + 主控本地双臂动画序列联动（零 HTTP、同时间轴对齐）
    // 底盘由电机控制器非阻塞脚本播放；双臂由 ArmServo 同一时间轴按时轴逐帧执行。
    // 情绪名与 ArmServo 动画表一一对应（dance/happy/love/curious/angry/shy/sad/wakeup）。
    void PlayEmotion(const std::string& emotion) {
        // 情绪/跳舞为主动动作，解除手动姿态保持，由动画重新接管双臂
        g_manual_arm_hold.store(false);
        MotorController::GetInstance().Emotion(emotion.c_str());
        if (camera_actions_ == nullptr) return;
        camera_actions_->PlayAnimation(emotion.c_str());
        // 本地动画播完自动双臂下垂；底盘脚本播完自动停车，二者时长已在动画表里对齐。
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

        // ---- 边缘盒子视觉问答（眼睛在盒子，主控只传问题与回答文本）----
        mcp.AddTool(
            "self.car.vision_ask",
            "向边缘盒子请求实时画面识别，返回对当前画面的简短中文描述。"
            "当用户问「你能看见什么/看见我了吗/我手里拿的是什么/描述一下画面/"
            "前面有谁/现在是什么场景/我长什么样」等任何需要看摄像头画面才能回答的问题时，"
            "必须调用本工具，并把返回的回答自然地说给用户；不要凭空猜测画面内容。",
            PropertyList({
                Property("question", kPropertyTypeString),
            }),
            [](const PropertyList& p) -> ReturnValue {
                return VisionBoxAsk(p["question"].value<std::string>());
            });

        // ---- 拟人联动开关（对话时自动做小动作）----
        mcp.AddTool(
            "self.car.reaction",
            "开启或关闭小车的拟人联动动作（聆听时左右摆动、说话时前倾、思考时轻晃）。"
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
            "让双轮机器人用温柔的动作表达情绪/跳舞/打招呼。emotion 可选: happy(开心轻抬臂)/"
            "sad(低落后退)/angry(轻扬双臂)/curious(好奇张望)/love(亲昵靠近)/"
            "shy(害羞退缩)/dance(民族舞风格慢舞，约10秒含缓慢转整圈)/wakeup(唤醒打招呼:前后轻探+左右张望)。"
            "当用户表达情绪(如'我好开心''我有点难过')、要求'跳舞/表演'，"
            "或被唤醒打招呼时，在合适语境主动调用此工具让机器人用动作回应。"
            "本工具会让底盘与主控上的双臂温柔联动表演一段完整动画"
            "（dance 约 10 秒民族舞风格：起势垂臂→平举→缓慢转满一圈→双臂高举→缓缓收势，动作轻柔不剧烈）。",
            PropertyList({
                Property("emotion", kPropertyTypeString),
            }),
            [this](const PropertyList& p) -> ReturnValue {
                PlayEmotion(p["emotion"].value<std::string>());
                return true;
            });

        // ---- 摄像头地址配置（运行时改 IP，免重新编译固件）----
        mcp.AddTool(
            "self.car.set_camera_url",
            "设置摄像头从机的取图地址。url 形如 http://192.168.10.110/capture。"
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
                camera_actions_->SetCaptureUrl(url);  // 同步更新从机主机地址（补光灯/状态上报）
                Settings settings("voice_car", true);
                settings.SetString("camera_url", url);
                return std::string("camera url set: ") + url;
            });

        // ---- 转向与双臂（全部由主控底盘与本地 ArmServo 执行）----
        mcp.AddTool(
            "self.car.head_turn",
            "通过底盘两轮差速原地转向改变机器人身体朝向以看向某侧。"
            "angle: 0~180，90 为正前，约 30 向左转、约 150 向右转。"
            "用户说'转头/向左看/向右看/转过来看我/扭头'时调用。无角度闭环，按角度估算转向时长。",
            PropertyList({
                Property("angle", kPropertyTypeInteger, 90, 0, 180),
            }),
            [](const PropertyList& p) -> ReturnValue {
                int delta = p["angle"].value<int>() - 90;
                if (delta < -90) delta = -90;
                if (delta > 90) delta = 90;
                if (delta == 0) {
                    MotorController::GetInstance().Stop();
                    return std::string("body turn: center");
                }
                // 约 12ms/度、45% 占空比：30°≈360ms，避免过冲；底盘为开环转向
                uint32_t duration = (uint32_t)(abs(delta) * 12);
                if (duration < 150) duration = 150;
                if (duration > 1200) duration = 1200;
                BasicMove(delta < 0 ? "left" : "right", 45, duration);
                return delta < 0 ? std::string("body turned left") : std::string("body turned right");
            });

        mcp.AddTool(
            "self.car.arm_action",
            "控制机器人双臂动作（主控板上的两个 SG90 舵机）。left/right 为「抬举角度」，范围 20~160："
            "20=自然下垂（放下该手）、90=水平前平举、160=高举（举起该手）。"
            "left 对应机器人的左手、right 对应机器人的右手（主控 ArmServo 内部已做唯一一次镜像，直接填即可）。"
            "只动一只手时只传对应参数，另一只传 -1 表示保持原姿态不变（不要把另一只设成 20）："
            "用户说'举起左手'设 left=160,right=-1；'放下左手'设 left=20,right=-1；"
            "'举起右手'设 right=160,left=-1；'放下右手'设 right=20,left=-1；"
            "'举起两只手'设 left=160,right=160；'放下两只手'设 left=20,right=20。"
            "执行后双臂会一直保持这个姿态不动，直到下一次手臂指令或情绪/跳舞动作，"
            "期间说话/待机都不会把手臂放下来。",
            PropertyList({
                Property("left", kPropertyTypeInteger, -1, -1, 160),
                Property("right", kPropertyTypeInteger, -1, -1, 160),
            }),
            [this](const PropertyList& p) -> ReturnValue {
                // 重要：ArmServo::SetDuty 内部已做唯一一次左臂镜像（180-a），
                // 这里必须直接传「抬举角」，绝不可再取 180-angle（会造成左臂二次镜像、方向全反）。
                int left = p["left"].value<int>();
                int right = p["right"].value<int>();
                g_manual_arm_hold.store(true);   // 保持姿态，直到下一次 arm_action 或情绪/跳舞
                bool ok = camera_actions_->Send(left, right, -1);
                return ok ? std::string("arms moved and held") : std::string("arm action failed (check camera IP/power)");
            });

        mcp.AddTool(
            "self.car.set_flash",
            "打开或关闭摄像头从机的 LED 补光灯（暗光环境拍照/找东西时用）。on=true 开、false 关。"
            "用户说'开灯/补光/打开手电筒/太暗了/关灯'时调用。",
            PropertyList({
                Property("on", kPropertyTypeBoolean),
            }),
            [this](const PropertyList& p) -> ReturnValue {
                bool on = p["on"].value<bool>();
                bool ok = camera_actions_->Send(-1, -1, on ? 1 : 0);
                return ok ? std::string(on ? "flash on" : "flash off") : std::string("flash failed");
            });

        // ---- 摄像头画面旋转（横装校正，运行时可调、掉电保存）----
        mcp.AddTool(
            "self.car.set_camera_rotation",
            "设置摄像头画面的顺时针旋转角度，只能是 0/90/180/270 之一。"
            "摄像头板横着装导致画面歪了时调用：画面倒向左就用90，倒向右就用270，完全上下颠倒用180，正常用0。"
            "设置后立即生效并断电保存，无需重新编译。用户说'画面歪了/把图像转正/旋转摄像头画面'时调用。",
            PropertyList({
                Property("degrees", kPropertyTypeInteger, 0, 0, 270),
            }),
            [this](const PropertyList& p) -> ReturnValue {
                int deg = p["degrees"].value<int>();
                if (deg != 0 && deg != 90 && deg != 180 && deg != 270) {
                    return std::string("rotation must be 0/90/180/270");
                }
                network_camera_->SetRotation(deg);
                Settings settings("voice_car", true);
                settings.SetInt("camera_rotation", deg);
                return std::string("camera rotation set to ") + std::to_string(deg) + " degrees";
            });

        // ---- 屏幕显示模式：大脸表情 / 文字 ----
        mcp.AddTool(
            "self.car.face_mode",
            "切换机器人屏幕的显示模式。face(默认): 智能分层——开机启动时显示\"正在初始化\"启动界面，"
            "系统启动完成后显示待机界面（顶栏 WiFi/电池图标，左列日期+星期、右列时间+电量百分比），"
            "唤醒/对话时显示占满屏幕的大眼睛+嘴表情（右上角同时显示电量百分比，充电时显示'充XX%'，随聆听/说话/眨眼变化），超时待机或命令待机后回到待机界面；"
            "text: 始终显示文字状态和对话字幕。用户说'切换表情/显示表情/变回文字/显示字幕'时调用。"
            "也可以长按触摸键 2 秒切换。设置掉电保存。",
            PropertyList({
                Property("mode", kPropertyTypeString),
            }),
            [this](const PropertyList& p) -> ReturnValue {
                std::string mode = p["mode"].value<std::string>();
                if (face_display_ == nullptr) {
                    return std::string("face display unavailable");
                }
                if (mode == "face") {
                    face_display_->SetFaceMode(true);
                    return std::string("face mode on");
                } else if (mode == "text") {
                    face_display_->SetFaceMode(false);
                    return std::string("text mode on");
                } else if (mode == "toggle") {
                    face_display_->ToggleFaceMode();
                    return std::string(face_display_->IsFaceMode() ? "face mode on" : "text mode on");
                }
                return std::string("mode must be face/text/toggle");
            });

        ESP_LOGI(TAG, "小车 MCP 工具已注册 (move/stop/status/reaction/emotion/set_camera_url/head_turn/arm_action/set_flash/set_camera_rotation/face_mode)；转向=底盘差速，情绪=底盘+双臂动画联动，屏幕=待机日期星期时间电量/唤醒大脸");
    }

public:
    VoiceTrackedCarBoard()
        : boot_button_(BOOT_BUTTON_GPIO),
          touch_button_(TOUCH_BUTTON_GPIO),
          volume_up_button_(VOLUME_UP_BUTTON_GPIO),
          volume_down_button_(VOLUME_DOWN_BUTTON_GPIO) {
        // 全局挂钩日志：本地串口原样输出，WiFi 就绪后同步发往边缘盒子留档
        static bool remote_log_hook_installed = false;
        if (!remote_log_hook_installed) {
            remote_log_hook_installed = true;
            g_orig_log_vprintf = esp_log_set_vprintf(RemoteLogVprintf);
        }
        // 开机打印上次复位原因：Brownout=电池/供电被拉塌；Panic/WDT=软件异常，接串口一眼区分
        const char* reset_str = "UNKNOWN";
        switch (esp_reset_reason()) {
            case ESP_RST_POWERON:  reset_str = "POWERON(正常上电)"; break;
            case ESP_RST_SW:       reset_str = "SW(软件重启)"; break;
            case ESP_RST_PANIC:    reset_str = "PANIC(崩溃复位)"; break;
            case ESP_RST_INT_WDT:  reset_str = "INT_WDT(中断看门狗)"; break;
            case ESP_RST_TASK_WDT: reset_str = "TASK_WDT(任务看门狗)"; break;
            case ESP_RST_WDT:      reset_str = "WDT(看门狗)"; break;
            case ESP_RST_DEEPSLEEP: reset_str = "DEEPSLEEP(深睡唤醒)"; break;
            case ESP_RST_BROWNOUT: reset_str = "BROWNOUT(欠压复位)"; break;
            default: break;
        }
        g_boot_reset_reason = reset_str;
        ESP_LOGW(TAG, "上次复位原因: %s", reset_str);

        InitializeDisplayI2c();
        InitializeDisplay();
        InitializeButtons();
        MotorController::GetInstance().Initialize();
        BatteryMonitor::GetInstance().Initialize();

        // 网络摄像头：URL 与旋转角度都存在 NVS，默认取 config.h 的宏；可通过语音工具运行时改，免重编译
        {
            Settings settings("voice_car", false);
            std::string url = settings.GetString("camera_url", NETWORK_CAMERA_URL);
#if MAINBOARD_CLOUD_VISION_ENABLED
            int rotation = settings.GetInt("camera_rotation", CAMERA_ROTATION_DEFAULT);
#else
            // 关闭主控云端视觉时忽略 NVS 里遗留的 90°，绝不在主控做 JPEG 解码/旋转/重编码
            int rotation = 0;
#endif
            network_camera_ = new NetworkCamera(url);
            network_camera_->SetRotation(rotation);
            camera_actions_ = new CameraActions(url);  // 本地双臂 + 从机补光灯/状态代理
            g_state_anim_actions = camera_actions_;    // 供对话状态联动与语调驱动使用
            MotorController::GetInstance().SetStateAnimationCallback(OnStateAnimation);
            static bool speech_arm_started = false;
            if (!speech_arm_started) {
                speech_arm_started = true;
                xTaskCreate(SpeechArmTask, "speech_arm", 4096, nullptr, 2, nullptr);
            }
            ESP_LOGI(TAG, "网络摄像头已配置: %s, 旋转=%d°, 从机=%s（双臂本地驱动, 主控云端视觉=%s）",
                     url.c_str(), rotation, camera_actions_->HostUrl().c_str(),
                     MAINBOARD_CLOUD_VISION_ENABLED ? "开启" : "关闭/眼睛移交边缘盒子");
        }
        InitializeTools();

        // 定时把小车状态推给从机网页（手机连从机 IP 即可同时看视频与状态）
        static bool state_report_started = false;
        if (!state_report_started) {
            state_report_started = true;
            xTaskCreate(StateReportTask, "state_report", 4096, nullptr, 2, nullptr);
        }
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

    // 默认不向小智暴露 Camera：不注册 self.camera.take_photo、不声明视觉扩展，
    // 彻底避免摄像头占流/HTTP 超时/JPEG 旋转重编码/云端 429 拖垮唤醒与稳定。
    // 眼睛功能由边缘盒子（UDP :8889）承担；仅在显式开启宏时才恢复云端视觉。
    virtual Camera* GetCamera() override {
#if MAINBOARD_CLOUD_VISION_ENABLED
        return network_camera_;
#else
        return nullptr;
#endif
    }

    // 电池电量上报：框架据此自动绘制右上角图标、低电量弹窗与语音提示，
    // 并让 self.get_device_status 向大模型报告电量（可语音问"还有多少电"）。
    virtual bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        auto& bat = BatteryMonitor::GetInstance();
        charging = bat.IsCharging();
        discharging = !charging;
        // 未充电且低于阈值时向框架报告 0%，触发"需要充电"弹窗 + 内置 OGG_LOW_BATTERY 语音；
        // 充电中或待机右侧百分比由 BatteryMonitor::GetLevel() 显示真实值，边充不误报。
        level = (bat.IsLow() && !charging) ? 0 : bat.GetLevel();
        return true;
    }
};

DECLARE_BOARD(VoiceTrackedCarBoard);
