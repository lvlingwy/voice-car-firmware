#ifndef FACE_DISPLAY_H
#define FACE_DISPLAY_H

#include "display/oled_display.h"
#include "device_state.h"

#include <lvgl.h>

// 分层显示层：继承 OledDisplay，复用 panel / LVGL / 锁 / 底层顶栏图标。
//
// 按设备状态自动分层（不依赖本地化字符串，轮询 GetDeviceState 枚举）：
//  - 启动/配网/激活/升级/通知：隐藏大脸与待机信息层，露出底层原生启动界面
//    （顶栏"正在初始化..."/网络提示 + 中央机器人图标），便于看到启动与配网状态。
//  - 待机 Idle：隐藏底层中央小圆脸(content_)与居中状态文字(status_label_)，
//    并清空"登录服务器..."等启动残留文字；系统启动完成时顶栏短暂提示"已就绪"2.5 秒。
//    保留顶栏(左上 WiFi 图标、右上框架电池图标)，叠加两列信息：
//      左列：日期 MM/DD + 中文两字星期（周一~周日）
//      右列：时间 HH:MM + 电量百分比（如 85%）
//    label 继承 screen 主题字体以使用运行时加载的 common 汉字字库，不显式绑定
//    basic 字库；时间取自 time()（联网后 OTA 同步），电量取自 BatteryMonitor。
//  - 唤醒/连接/聆听/说话：显示占满屏的大脸（两只眼睛+一张嘴），
//    右上角叠加电量百分比（充电时显示"充XX%"），盖住底层文字；
//    按状态 + 情绪 + 随机眨眼 + 说话嘴动驱动。
//  - 超时回到待机或语音命令待机：重新切回待机信息层。
//
// face/text 两种偏好（MCP self.car.face_mode() 或触摸键长按切换，掉电保存）：
//  - face 模式（默认）：按上面的规则自动分层。
//  - text 模式：始终露出底层文字界面，不显示大脸，也不叠加两列信息。
class FaceDisplay : public OledDisplay {
public:
    FaceDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel, int width,
                int height, bool mirror_x, bool mirror_y);
    ~FaceDisplay();

    void SetupUI() override;
    bool SetEmotion(const char* emotion) override;
    void SetStatus(const char* status) override;

    void SetFaceMode(bool face_mode);
    bool IsFaceMode() const { return face_mode_; }
    void ToggleFaceMode();

private:
    // 大脸层（全屏黑底，盖住底层文字）
    lv_obj_t* face_layer_ = nullptr;
    lv_obj_t* eye_l_ = nullptr;
    lv_obj_t* eye_r_ = nullptr;
    lv_obj_t* pupil_l_ = nullptr;
    lv_obj_t* pupil_r_ = nullptr;
    lv_obj_t* mouth_ = nullptr;
    lv_obj_t* face_batt_label_ = nullptr;   // 大脸层右上角电量百分比

    // 待机信息层：左列日期/星期，右列时间/电量百分比
    lv_obj_t* idle_info_ = nullptr;
    lv_obj_t* date_label_ = nullptr;
    lv_obj_t* week_label_ = nullptr;
    lv_obj_t* clock_label_ = nullptr;
    lv_obj_t* batt_label_ = nullptr;

    lv_timer_t* anim_timer_ = nullptr;

    bool face_mode_ = true;
    char emotion_[32] = {0};
    int blink_countdown_ = 45;   // 距下次眨眼（tick，80ms）
    int blink_remaining_ = 0;    // 眨眼持续（tick）
    int talk_phase_ = 0;         // 说话嘴动相位
    int gaze_phase_ = 0;         // 思考/侧目相位
    int last_date_day_ = -1;     // 上次刷新日期的"一年中的第几天"，跨天更新
    int last_clock_min_ = -2;    // 上次刷新时间的"一天中的第几分钟"，跨分钟更新
    int last_battery_pct_ = -1;  // 上次绘制的电量百分比，变化才重绘
    bool last_battery_charging_ = false;
    int last_face_battery_pct_ = -1;  // 大脸层右上角电量
    bool last_face_charging_ = false;
    DeviceState last_state_ = kDeviceStateUnknown;
    bool boot_ready_shown_ = false;  // 本次开机是否已提示过"已就绪"

    static void AnimTick(lv_timer_t* timer);
    static bool IsFaceState(DeviceState state);
    void ApplyState(DeviceState state);
    void UpdateIdleInfo();
    void UpdateFaceBattery();
    void DrawFace(int eye_h, int pupil_dx, int pupil_dy, int mouth_w, int mouth_h,
                  bool show_pupil);
    void ShowFaceLayer(bool show);
};

#endif // FACE_DISPLAY_H
