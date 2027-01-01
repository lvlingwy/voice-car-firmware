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

#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>

#define TAG "VoiceTrackedCar"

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
        MotorController::GetInstance().Move(L, R, duration);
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
                ArmServo::GetInstance().SetPose(left, right);
                return std::string("arms moved and held");
            });

        ESP_LOGI(TAG, "小车 MCP 工具已注册 (move/stop/status/reaction/emotion/set_camera_url/face_mode/arm_action)；屏幕=待机日期星期时间电量/唤醒大脸，双臂=主控 GPIO17/18");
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
};

DECLARE_BOARD(VoiceTrackedCarBoard);
