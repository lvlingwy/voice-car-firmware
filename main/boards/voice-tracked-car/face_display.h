#ifndef FACE_DISPLAY_H
#define FACE_DISPLAY_H

#include "display/oled_display.h"
#include "device_state.h"

#include <lvgl.h>

// 分层显示层：继承 OledDisplay，复用 panel / LVGL / 锁 / 底层文字 UI。
//
// 两按设备状态自动分层（不依赖本地化字符串，轮询 GetDeviceState 枚举）：
//  - 待机 Idle：隐藏大脸层，露出底层 OledDisplay 的文字界面（顶部 HH:MM 时间 +
//    正中机器人小脸 + 右上框架电池图标），并在右侧空区 x=84 叠加三行
//    "日期 / 星期 / 电量%"（MM/DD + 中文两字"周一~周日" + 85%；
//    label 继承 screen 主题字体以使用运行时加载的 common 汉字字库，不显式绑定 basic 字库；
//    系统时间取自 time()，联网后由 OTA 同步；电量取自 BatteryMonitor 的 ADC1 分压采样）。
//  - 唤醒/聆听/说话/连接/情绪：显示占满屏的大脸（两只眼睛+一张嘴），
//    盖住底层文字；按状态 + 情绪 + 随机眨眼 + 说话嘴动驱动。
//
// face/text 两种偏好（MCP self.car.face_mode() 或触摸键长按切换，掉电保存）：
//  - face 模式（默认）：按上面的规则自动分层。
//  - text 模式：始终露出底层文字界面，不显示大脸，也不叠加日期星期。
class FaceDisplay : public OledDisplay {
public:
    FaceDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel, int width,
                int height, bool mirror_x, bool mirror_y);
    ~FaceDisplay();

    void SetupUI() override;
    bool SetEmotion(const char* emotion) override;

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

    // 待机信息层（右侧叠加：日期 / 星期 / 电量%），底层时间+小脸仍可见
    lv_obj_t* idle_info_ = nullptr;
    lv_obj_t* date_label_ = nullptr;
    lv_obj_t* week_label_ = nullptr;
    lv_obj_t* batt_label_ = nullptr;

    lv_timer_t* anim_timer_ = nullptr;

    bool face_mode_ = true;
    char emotion_[32] = {0};
    int blink_countdown_ = 45;   // 距下次眨眼（tick，80ms）
    int blink_remaining_ = 0;    // 眨眼持续（tick）
    int talk_phase_ = 0;         // 说话嘴动相位
    int gaze_phase_ = 0;         // 思考/侧目相位
    int last_date_day_ = -1;     // 上次刷新日期的"一年中的第几天"，跨天更新
    int last_battery_pct_ = -1;  // 上次绘制的电量百分比，变化才重绘
    DeviceState last_state_ = kDeviceStateUnknown;

    static void AnimTick(lv_timer_t* timer);
    void ApplyState(DeviceState state);
    void UpdateIdleInfo();
    void DrawFace(int eye_h, int pupil_dx, int pupil_dy, int mouth_w, int mouth_h,
                  bool show_pupil);
    void ShowFaceLayer(bool show);
};

#endif // FACE_DISPLAY_H
