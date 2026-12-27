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
#include "network_camera.h"
#include "camera_actions.h"
#include "face_display.h"
#include "battery_monitor.h"
#include "settings.h"

#include <cstdlib>
#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_system.h>

#define TAG "VoiceTrackedCar"

// 对话状态 -> 摄像头从机双臂短动画（静态回调，供 MotorController 状态任务调用）
// 2026-12-27 最终方案：手臂按 90° 中位水平安装，抬举角 20=下垂 / 90=平举 / 160=高举。
// 开机、待机、静置时从机默认且持续保持双臂下垂（center=20）；唤醒/说话/思考时循环轻抬，
// 回到 idle 再下发 center 恢复下垂；情绪/跳舞播完自动回下垂。
// 用文件级指针指向板卡单例的 CameraActions；DECLARE_BOARD 保证板卡为单例。
static CameraActions* g_state_anim_actions = nullptr;
static void OnStateAnimation(DeviceState state) {
#if !STATE_ARM_ANIMATIONS
    // 降载档：状态切换不驱动双臂舵机（避免 SG90 频繁摆动发热 + 电流尖峰 + 主控频繁发 HTTP）
    (void)state;
    return;
#else
    if (g_state_anim_actions == nullptr) return;
    switch (state) {
        case kDeviceStateListening:   g_state_anim_actions->PlayAnimation("listen");  break;
        case kDeviceStateSpeaking:    g_state_anim_actions->PlayAnimation("speak");   break;
        case kDeviceStateConnecting:  g_state_anim_actions->PlayAnimation("think");   break;
        case kDeviceStateIdle:        g_state_anim_actions->PlayAnimation("center");  break;
        default: break;  // 配网/升级/激活等不联动
    }
#endif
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

    // 情绪动作：底盘脚本 + 从机双臂动画序列联动
    // 底盘由电机控制器非阻塞脚本播放（含转向摆动）；双臂经一条 HTTP 交给 ESP32-CAM 从机按时轴播放。
    // 情绪名与从机动画名一一对应（dance/happy/love/curious/angry/shy/sad/wakeup）。
    void PlayEmotion(const std::string& emotion) {
        MotorController::GetInstance().Emotion(emotion.c_str());
        if (camera_actions_ == nullptr) return;
        camera_actions_->PlayAnimation(emotion.c_str());
        // 从机动画播完自动回中位；底盘脚本播完自动停车，二者时长已在动画表里对齐。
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
            "本工具会让底盘与摄像头从机上的双臂温柔联动表演一段完整动画"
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
                camera_actions_->SetCaptureUrl(url);  // 同步更新动作主机地址
                Settings settings("voice_car", true);
                settings.SetString("camera_url", url);
                return std::string("camera url set: ") + url;
            });

        // ---- 转向与双臂（转向交给底盘，双臂交给 ESP32-CAM 从机）----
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
            "控制机器人双臂动作（摄像头从机上的两个舵机）。left/right 为抬举角度，范围 20~160："
            "20=自然下垂（开机/待机/静置默认，平时保持下垂）、90=水平前平举（舵机中位）、160=高举。"
            "两个参数分别给左右臂角度；默认 20 下垂。"
            "用户说'抬手/挥手/张开手臂/举手/摆手/抱一下'时调用；打招呼单臂平举可设 left=90,right=20；双臂高举设 left=160,right=160。",
            PropertyList({
                Property("left", kPropertyTypeInteger, 20, 20, 160),
                Property("right", kPropertyTypeInteger, 20, 20, 160),
            }),
            [this](const PropertyList& p) -> ReturnValue {
                // 抬举角语义：20=下垂、90=平举、160=高举；左臂舵机镜像、右臂同向
                int left = 180 - p["left"].value<int>();
                int right = p["right"].value<int>();
                bool ok = camera_actions_->Send(left, right, -1);
                return ok ? std::string("arms moved") : std::string("arm action failed (check camera IP/power)");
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
            int rotation = settings.GetInt("camera_rotation", CAMERA_ROTATION_DEFAULT);
            network_camera_ = new NetworkCamera(url);
            network_camera_->SetRotation(rotation);
            camera_actions_ = new CameraActions(url);  // 双臂/补光灯经从机 HTTP 执行
            g_state_anim_actions = camera_actions_;    // 供对话状态联动回调使用
            MotorController::GetInstance().SetStateAnimationCallback(OnStateAnimation);
            ESP_LOGI(TAG, "网络摄像头已配置: %s, 旋转=%d°, 动作=%s",
                     url.c_str(), rotation, camera_actions_->ActionUrl().c_str());
        }
        InitializeTools();
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(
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
