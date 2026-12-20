#include "face_display.h"
#include "application.h"
#include "settings.h"

#include <esp_log.h>
#include <cstdlib>
#include <cstring>

#define TAG "FaceDisplay"

// 单色 OLED：lv_color_white() 为点亮像素。脸层用黑底 + 白色眼睛/嘴。
static inline lv_color_t Ink() { return lv_color_white(); }

FaceDisplay::FaceDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                         int width, int height, bool mirror_x, bool mirror_y)
    : OledDisplay(panel_io, panel, width, height, mirror_x, mirror_y) {
    Settings settings("voice_car", false);
    face_mode_ = settings.GetInt("face_mode", 1) != 0;
}

FaceDisplay::~FaceDisplay() {
    if (anim_timer_ != nullptr) {
        lv_timer_delete(anim_timer_);
        anim_timer_ = nullptr;
    }
}

void FaceDisplay::SetupUI() {
    // 先让基类把文字 UI 和主题建好（face/text 切换时露出）
    OledDisplay::SetupUI();

    DisplayLockGuard lock(this);
    auto screen = lv_screen_active();

    // 全屏脸层：不透明黑底，盖在文字 UI 之上；move_foreground 保证在最前
    face_layer_ = lv_obj_create(screen);
    lv_obj_set_size(face_layer_, width_, height_);
    lv_obj_set_pos(face_layer_, 0, 0);
    lv_obj_set_style_bg_color(face_layer_, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(face_layer_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(face_layer_, 0, 0);
    lv_obj_set_style_pad_all(face_layer_, 0, 0);
    lv_obj_set_style_radius(face_layer_, 0, 0);
    lv_obj_clear_flag(face_layer_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_move_foreground(face_layer_);

    // 两只眼睛（白色圆角矩形，radius 大 => 胶囊/圆）
    auto make_eye = [&](lv_obj_t*& eye, lv_obj_t*& pupil) {
        eye = lv_obj_create(face_layer_);
        lv_obj_set_size(eye, 40, 34);
        lv_obj_set_style_bg_color(eye, Ink(), 0);
        lv_obj_set_style_bg_opa(eye, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(eye, 0, 0);
        lv_obj_set_style_pad_all(eye, 0, 0);
        lv_obj_set_style_radius(eye, 16, 0);
        lv_obj_clear_flag(eye, LV_OBJ_FLAG_SCROLLABLE);

        pupil = lv_obj_create(eye);           // 黑色瞳孔，挖在眼睛里
        lv_obj_set_size(pupil, 12, 12);
        lv_obj_set_style_bg_color(pupil, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(pupil, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(pupil, 0, 0);
        lv_obj_set_style_pad_all(pupil, 0, 0);
        lv_obj_set_style_radius(pupil, 6, 0);
        lv_obj_clear_flag(pupil, LV_OBJ_FLAG_SCROLLABLE);
    };
    make_eye(eye_l_, pupil_l_);
    make_eye(eye_r_, pupil_r_);
    lv_obj_set_pos(eye_l_, 16, 8);
    lv_obj_set_pos(eye_r_, 72, 8);

    // 嘴（白色圆角矩形）
    mouth_ = lv_obj_create(face_layer_);
    lv_obj_set_size(mouth_, 34, 8);
    lv_obj_set_style_bg_color(mouth_, Ink(), 0);
    lv_obj_set_style_bg_opa(mouth_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(mouth_, 0, 0);
    lv_obj_set_style_pad_all(mouth_, 0, 0);
    lv_obj_set_style_radius(mouth_, 4, 0);
    lv_obj_clear_flag(mouth_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(mouth_, 47, 46);

    // 80ms 定时器：轮询状态 + 眨眼 + 嘴动
    anim_timer_ = lv_timer_create(AnimTick, 80, this);

    if (face_mode_) {
        lv_obj_clear_flag(face_layer_, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(face_layer_, LV_OBJ_FLAG_HIDDEN);
    }
    ESP_LOGI(TAG, "大脸表情就绪，默认模式=%s", face_mode_ ? "表情" : "文字");
}

bool FaceDisplay::SetEmotion(const char* emotion) {
    // 只记录，绘制交给 timer，避免跨线程操作 LVGL
    if (emotion != nullptr) {
        strncpy(emotion_, emotion, sizeof(emotion_) - 1);
        emotion_[sizeof(emotion_) - 1] = '\0';
    }
    return true;
}

void FaceDisplay::SetFaceMode(bool face_mode) {
    if (face_mode_ == face_mode) return;
    face_mode_ = face_mode;
    {
        DisplayLockGuard lock(this);
        if (face_layer_ != nullptr) {
            if (face_mode_) {
                lv_obj_clear_flag(face_layer_, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(face_layer_, LV_OBJ_FLAG_HIDDEN);
            }
        }
    }
    Settings settings("voice_car", true);
    settings.SetInt("face_mode", face_mode_ ? 1 : 0);
    ESP_LOGI(TAG, "模式切换为 %s", face_mode_ ? "表情" : "文字");
}

void FaceDisplay::ToggleFaceMode() {
    SetFaceMode(!face_mode_);
}

void FaceDisplay::AnimTick(lv_timer_t* timer) {
    // LVGL timer 回调运行于 LVGL 任务上下文（已持 port 锁），直接操作对象即可，
    // 不要再加 DisplayLockGuard，否则可能递归加锁（与 lvgl_gif.cc 的 timer 惯例一致）。
    auto* self = static_cast<FaceDisplay*>(lv_timer_get_user_data(timer));
    if (!self->face_mode_ || self->face_layer_ == nullptr) return;
    self->ApplyState(Application::GetInstance().GetDeviceState());
}

void FaceDisplay::DrawFace(int eye_h, int pupil_dx, int pupil_dy, int mouth_w, int mouth_h,
                           bool show_pupil) {
    if (eye_l_ == nullptr) return;

    // 眼睛：高度可变（眨眼/眯眼），宽度固定，radius 随高度保持胶囊
    lv_obj_set_height(eye_l_, eye_h);
    lv_obj_set_height(eye_r_, eye_h);
    lv_obj_set_style_radius(eye_l_, eye_h / 2, 0);
    lv_obj_set_style_radius(eye_r_, eye_h / 2, 0);

    // 瞳孔：眼睛内居中 + 偏移；眨眼时隐藏
    if (show_pupil) {
        lv_obj_clear_flag(pupil_l_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(pupil_r_, LV_OBJ_FLAG_HIDDEN);
        int py = (eye_h - 12) / 2 + pupil_dy;
        lv_obj_set_pos(pupil_l_, 14 + pupil_dx, py);
        lv_obj_set_pos(pupil_r_, 14 + pupil_dx, py);
    } else {
        lv_obj_add_flag(pupil_l_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(pupil_r_, LV_OBJ_FLAG_HIDDEN);
    }

    // 嘴：宽高可变（说话开合），保持水平居中
    lv_obj_set_size(mouth_, mouth_w, mouth_h);
    lv_obj_set_style_radius(mouth_, mouth_h / 2, 0);
    lv_obj_set_pos(mouth_, (width_ - mouth_w) / 2, 48 - mouth_h / 2);
}

void FaceDisplay::ApplyState(DeviceState state) {
    // 眨眼调度：随机 3.6~6.4 秒一次，持续 2 tick（160ms）
    if (--blink_countdown_ <= 0) {
        blink_remaining_ = 2;
        blink_countdown_ = 45 + (rand() % 35);
    }

    int eye_h = 34;
    int pupil_dx = 0;
    int pupil_dy = 0;
    int mouth_w = 30;
    int mouth_h = 6;
    bool show_pupil = true;
    bool blinking = blink_remaining_ > 0;
    if (blinking) blink_remaining_--;

    switch (state) {
        case kDeviceStateListening:   // 聆听：眼睛睁大、瞳孔偏上，嘴收成一条线
            eye_h = 38; pupil_dy = -5; mouth_w = 26; mouth_h = 4;
            break;
        case kDeviceStateSpeaking:    // 说话：嘴随相位开合
            eye_h = 32;
            talk_phase_++;
            mouth_h = 4 + ((talk_phase_ / 2) % 5) * 3;   // 4..16
            mouth_w = 22;
            break;
        case kDeviceStateConnecting:  // 思考/连接：瞳孔左右游移
            eye_h = 30;
            gaze_phase_++;
            pupil_dx = ((gaze_phase_ / 4) % 2) ? 5 : -5;
            mouth_w = 18; mouth_h = 4;
            break;
        case kDeviceStateIdle:
        default:                      // 待机：睁眼、微笑
            eye_h = 34; pupil_dx = 0; mouth_w = 30; mouth_h = 6;
            break;
    }

    // 情绪增强（SetEmotion 记录的名字），优先级高于基础状态
    if (strstr(emotion_, "happy") || strstr(emotion_, "love") || strstr(emotion_, "wakeup")) {
        eye_h = 18;                 // 眯眼笑
        mouth_w = 40; mouth_h = 14; // 大笑
    } else if (strstr(emotion_, "sad") || strstr(emotion_, "shy")) {
        eye_h = 24; mouth_w = 18; mouth_h = 4;
    } else if (strstr(emotion_, "angry")) {
        eye_h = 22; pupil_dy = 3; mouth_w = 24; mouth_h = 4;
    } else if (strstr(emotion_, "curious") || strstr(emotion_, "surprised")) {
        eye_h = 40; pupil_dy = -4; mouth_w = 12; mouth_h = 12; // O 形嘴
    } else if (strstr(emotion_, "dance")) {
        eye_h = 28;
        mouth_w = 26;
        mouth_h = 6 + ((talk_phase_ / 2) % 5) * 3;
    }

    if (blinking) {
        eye_h = 3;
        show_pupil = false;
    }

    DrawFace(eye_h, pupil_dx, pupil_dy, mouth_w, mouth_h, show_pupil);
}
