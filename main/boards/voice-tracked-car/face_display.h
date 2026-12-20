#ifndef FACE_DISPLAY_H
#define FACE_DISPLAY_H

#include "display/oled_display.h"
#include "device_state.h"

#include <lvgl.h>

// 大脸表情显示层：在 128x64 单色 OLED 上绘制"两只眼睛 + 一张嘴"占满屏的像素脸，
// 借鉴瓦楞桌面机器人的观感。继承 OledDisplay 复用 panel / LVGL / 锁，
// 在 SetupUI() 之后叠加一层全屏脸层（不透明盖住原文字 UI）。
//
// 驱动方式：
//  - 一个 lv_timer 每 80ms 轮询 Application::GetDeviceState()（枚举，不受语言影响），
//    按 idle/listening/speaking/connecting 切换表情；叠加随机眨眼与说话嘴动。
//  - SetEmotion() 只记录情绪名到内部缓冲，由 timer 统一绘制，避免跨线程直接操作 LVGL。
//  - face/text 两种模式：脸层隐藏时露出原 OledDisplay 的文字/字幕 UI。
//    默认脸模式，可用 MCP 工具 self.car.face_mode() 或 BOOT 键长按切换，掉电保存。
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
    lv_obj_t* face_layer_ = nullptr;
    lv_obj_t* eye_l_ = nullptr;
    lv_obj_t* eye_r_ = nullptr;
    lv_obj_t* pupil_l_ = nullptr;
    lv_obj_t* pupil_r_ = nullptr;
    lv_obj_t* mouth_ = nullptr;
    lv_timer_t* anim_timer_ = nullptr;

    bool face_mode_ = true;
    char emotion_[32] = {0};
    int blink_countdown_ = 45;   // 距下次眨眼（tick，80ms）
    int blink_remaining_ = 0;    // 眨眼持续（tick）
    int talk_phase_ = 0;         // 说话嘴动相位
    int gaze_phase_ = 0;         // 思考/侧目相位

    static void AnimTick(lv_timer_t* timer);
    void ApplyState(DeviceState state);
    void DrawFace(int eye_h, int pupil_dx, int pupil_dy, int mouth_w, int mouth_h,
                  bool show_pupil);
};

#endif // FACE_DISPLAY_H
