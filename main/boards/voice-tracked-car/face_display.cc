#include "face_display.h"
#include "application.h"
#include "battery_monitor.h"
#include "settings.h"

#include <esp_log.h>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <ctime>

#define TAG "FaceDisplay"

// 单色 OLED：lv_color_white() 为点亮像素。脸层用黑底 + 白色眼睛/嘴。
static inline lv_color_t Ink() { return lv_color_white(); }

// 星期用中文两字：周一~周日（tm_wday 0=周日）
// 注意：不要显式指定 BUILTIN_TEXT_FONT(basic 仅 926 字、不含"周/二~六/日")，
// 让 label 继承 screen 主题字体——Assets 启动时会加载 common 字库(6845 汉字)。
static const char* kWeekdays[] = {"周日", "周一", "周二", "周三", "周四", "周五", "周六"};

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
    // 先让基类把顶栏（左上 WiFi 图标、右上电池图标）和主题建好
    OledDisplay::SetupUI();

    DisplayLockGuard lock(this);
    auto screen = lv_screen_active();

    // ---------- 待机信息层：y=16~64 两列布局 ----------
    // 左列：日期 MM/DD + 中文两字星期；右列：时间 HH:MM + 电量百分比
    // 底层 content_（中央小圆脸）和 status_label_（居中时间）在待机时隐藏，
    // 顶栏 y=0~16 保留（左上 WiFi 图标、右上框架电池图标）。
    idle_info_ = lv_obj_create(screen);
    lv_obj_set_size(idle_info_, width_, height_ - 16);
    lv_obj_set_pos(idle_info_, 0, 16);
    lv_obj_set_style_bg_opa(idle_info_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(idle_info_, 0, 0);
    lv_obj_set_style_pad_all(idle_info_, 0, 0);
    lv_obj_clear_flag(idle_info_, LV_OBJ_FLAG_SCROLLABLE);

    // 不设 text_color：继承 screen 的文字色（单色屏与背景反相，保证可见）
    auto make_label = [&](lv_obj_t*& label, int x, int y, int w, bool right) {
        label = lv_label_create(idle_info_);
        lv_obj_set_pos(label, x, y);
        if (w > 0) {
            lv_obj_set_width(label, w);
            lv_label_set_long_mode(label, LV_LABEL_LONG_CLIP);
            if (right) lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_RIGHT, 0);
        }
        lv_label_set_text(label, "");
    };
    make_label(date_label_,   3,  2, 56, false);   // 左列上：日期
    make_label(week_label_,   3, 22, 56, false);   // 左列下：星期
    make_label(clock_label_, 69,  2, 56, true);    // 右列上：时间（右对齐）
    make_label(batt_label_,  69, 22, 56, true);    // 右列下：电量%（右对齐）

    // ---------- 大脸层：全屏黑底，盖在底层文字 UI 之上（仅唤醒/对话时显示） ----------
    face_layer_ = lv_obj_create(screen);
    lv_obj_set_size(face_layer_, width_, height_);
    lv_obj_set_pos(face_layer_, 0, 0);
    lv_obj_set_style_bg_color(face_layer_, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(face_layer_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(face_layer_, 0, 0);
    lv_obj_set_style_pad_all(face_layer_, 0, 0);
    lv_obj_set_style_radius(face_layer_, 0, 0);
    lv_obj_clear_flag(face_layer_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_move_foreground(face_layer_);   // 保证在最前，盖住 idle_info_ 与底层文字

    // 大脸层右上角电量数字（仅数字，不带 %，10px 小字，避免在脸上显得突兀；充电状态见待机层）
    // 注意：screen 的主题文字色是黑色（配浅底），大脸层底色是纯黑，必须显式设白字，
    // 否则黑字黑底完全看不见（此前“唤醒不显示电量”的根因）。
    face_batt_label_ = lv_label_create(face_layer_);
    lv_obj_set_pos(face_batt_label_, 101, 0);
    lv_obj_set_width(face_batt_label_, 26);
    lv_label_set_long_mode(face_batt_label_, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_align(face_batt_label_, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_color(face_batt_label_, Ink(), 0);
#if LV_FONT_MONTSERRAT_10
    lv_obj_set_style_text_font(face_batt_label_, &lv_font_montserrat_10, 0);
#endif
    lv_label_set_text(face_batt_label_, "");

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
    // 眼睛整体下移 3px，让出顶部 0~16 给右上角电量百分比（避免白字压在白眼睛上）
    lv_obj_set_pos(eye_l_, 16, 17);
    lv_obj_set_pos(eye_r_, 72, 17);

    // 嘴（白色圆角矩形）
    mouth_ = lv_obj_create(face_layer_);
    lv_obj_set_size(mouth_, 34, 8);
    lv_obj_set_style_bg_color(mouth_, Ink(), 0);
    lv_obj_set_style_bg_opa(mouth_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(mouth_, 0, 0);
    lv_obj_set_style_pad_all(mouth_, 0, 0);
    lv_obj_set_style_radius(mouth_, 4, 0);
    lv_obj_clear_flag(mouth_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(mouth_, 47, 52);

    // 电量标签始终压在最上层（眼睛/嘴在后创建，避免遮挡或白字压在白眼睛上）
    lv_obj_move_foreground(face_batt_label_);

    // 80ms 定时器：轮询状态 + 眨眼 + 嘴动
    anim_timer_ = lv_timer_create(AnimTick, 80, this);

    // 首帧：两层都先隐藏，交给 AnimTick 按设备状态决定（避免上电瞬间闪现）
    ShowFaceLayer(false);
    lv_obj_add_flag(idle_info_, LV_OBJ_FLAG_HIDDEN);

    ESP_LOGI(TAG, "分层显示就绪：启动=原生启动界面 / 待机=左日期星期+右时间电量+顶栏电池图标 / 唤醒对话=大脸+右上角电量；默认模式=%s",
             face_mode_ ? "表情" : "文字");
}

bool FaceDisplay::SetEmotion(const char* emotion) {
    // 只记录，绘制交给 timer，避免跨线程操作 LVGL
    if (emotion != nullptr) {
        strncpy(emotion_, emotion, sizeof(emotion_) - 1);
        emotion_[sizeof(emotion_) - 1] = '\0';
    }
    return true;
}

void FaceDisplay::SetStatus(const char* status) {
    // 待机时的时间由 idle_info_ 右列绘制，屏蔽框架居中状态栏（含"待命"/"HH:MM"），
    // 并顺手清空激活阶段残留的"登录服务器..."，避免状态文字卡住或在切换瞬间闪现。
    // 非待机/文字模式保持框架原行为。
    if (face_mode_ && Application::GetInstance().GetDeviceState() == kDeviceStateIdle) {
        DisplayLockGuard lock(this);
        if (status_label_ != nullptr && lv_label_get_text(status_label_)[0] != '\0') {
            lv_label_set_text(status_label_, "");
        }
        return;
    }
    OledDisplay::SetStatus(status);
}

void FaceDisplay::SetFaceMode(bool face_mode) {
    if (face_mode_ == face_mode) return;
    face_mode_ = face_mode;
    last_state_ = kDeviceStateUnknown;   // 强制下次 tick 重新应用层次
    Settings settings("voice_car", true);
    settings.SetInt("face_mode", face_mode_ ? 1 : 0);
    ESP_LOGI(TAG, "模式切换为 %s", face_mode_ ? "表情" : "文字");
}

void FaceDisplay::ToggleFaceMode() {
    SetFaceMode(!face_mode_);
}

void FaceDisplay::ShowFaceLayer(bool show) {
    if (face_layer_ == nullptr) return;
    if (show) {
        lv_obj_clear_flag(face_layer_, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(face_layer_, LV_OBJ_FLAG_HIDDEN);
    }
}

void FaceDisplay::AnimTick(lv_timer_t* timer) {
    // LVGL timer 回调运行于 LVGL 任务上下文（已持 port 锁），直接操作对象即可，
    // 不要再加 DisplayLockGuard，否则可能递归加锁（与 lvgl_gif.cc 的 timer 惯例一致）。
    auto* self = static_cast<FaceDisplay*>(lv_timer_get_user_data(timer));
    if (self == nullptr) return;

    if (!self->face_mode_) {
        // 文字模式：两层都不显示，露出纯底层文字界面（时间/字幕）
        if (self->face_layer_ != nullptr &&
            !lv_obj_has_flag(self->face_layer_, LV_OBJ_FLAG_HIDDEN)) {
            self->ShowFaceLayer(false);
        }
        if (self->idle_info_ != nullptr &&
            !lv_obj_has_flag(self->idle_info_, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_add_flag(self->idle_info_, LV_OBJ_FLAG_HIDDEN);
        }
        if (self->content_ != nullptr) lv_obj_clear_flag(self->content_, LV_OBJ_FLAG_HIDDEN);
        if (self->status_label_ != nullptr) lv_obj_clear_flag(self->status_label_, LV_OBJ_FLAG_HIDDEN);
        return;
    }

    self->ApplyState(Application::GetInstance().GetDeviceState());
}

void FaceDisplay::UpdateFaceBattery() {
    if (face_batt_label_ == nullptr) return;
    auto& bat = BatteryMonitor::GetInstance();
    int pct = bat.GetLevel();
    bool charging = bat.IsCharging();
    if (pct == last_face_battery_pct_ && charging == last_face_charging_) return;
    last_face_battery_pct_ = pct;
    last_face_charging_ = charging;
    char buf[16];
    // 只显示纯数字（不带 %、不显示"充"），充电状态仍在待机层显示"充XX%"
    snprintf(buf, sizeof(buf), "%d", pct);
    lv_label_set_text(face_batt_label_, buf);
}

void FaceDisplay::UpdateIdleInfo() {
    // 电量百分比：BatteryMonitor 内部 2 秒节流采样 + 中值/指数滤波，仅变化时重绘
    auto& bat = BatteryMonitor::GetInstance();
    int pct = bat.GetLevel();
    bool charging = bat.IsCharging();
    if (pct != last_battery_pct_ || charging != last_battery_charging_) {
        last_battery_pct_ = pct;
        last_battery_charging_ = charging;
        if (batt_label_ != nullptr) {
            char buf[16];
            if (charging) snprintf(buf, sizeof(buf), "充%d%%", pct);
            else snprintf(buf, sizeof(buf), "%d%%", pct);
            lv_label_set_text(batt_label_, buf);
        }
    }

    time_t now = time(NULL);
    struct tm tm_now;
    localtime_r(&now, &tm_now);
    bool time_synced = (tm_now.tm_year >= 2025 - 1900);

    // 右列上：时间 HH:MM（跨分钟才重绘）
    int min_key = tm_now.tm_hour * 60 + tm_now.tm_min;
    if (min_key != last_clock_min_) {
        last_clock_min_ = min_key;
        if (clock_label_ != nullptr) {
            char buf[12];
            if (time_synced) {
                snprintf(buf, sizeof(buf), "%02d:%02d", tm_now.tm_hour, tm_now.tm_min);
            } else {
                snprintf(buf, sizeof(buf), "--:--");
            }
            lv_label_set_text(clock_label_, buf);
        }
    }

    if (date_label_ == nullptr || week_label_ == nullptr) return;

    // 系统时间未同步（OTA 尚未写 settimeofday）：显示占位，避免 1970 乱日期
    if (!time_synced) {
        if (last_date_day_ != -2) {
            last_date_day_ = -2;
            lv_label_set_text(date_label_, "--/--");
            lv_label_set_text(week_label_, "周-");
        }
        return;
    }

    int day_key = tm_now.tm_year * 1000 + tm_now.tm_yday;   // 跨天/首次才重绘
    if (day_key == last_date_day_) return;
    last_date_day_ = day_key;

    char buf[24];
    snprintf(buf, sizeof(buf), "%02d/%02d", tm_now.tm_mon + 1, tm_now.tm_mday);
    lv_label_set_text(date_label_, buf);

    int w = tm_now.tm_wday;
    if (w < 0 || w > 6) w = 0;
    lv_label_set_text(week_label_, kWeekdays[w]);
}

// 只有唤醒后的对话阶段才显示大脸。开机启动/配网/激活/升级/通知等状态
// 一律露出底层原生启动界面（"正在初始化..."、网络提示与机器人图标）。
bool FaceDisplay::IsFaceState(DeviceState state) {
    return state == kDeviceStateConnecting ||
           state == kDeviceStateListening ||
           state == kDeviceStateSpeaking;
}

void FaceDisplay::ApplyState(DeviceState state) {
    bool idle = (state == kDeviceStateIdle);
    bool face = IsFaceState(state);

    // 设备状态切换时，切换显示层次
    if (state != last_state_) {
        DeviceState prev_state = last_state_;
        last_state_ = state;
        ShowFaceLayer(face);   // 仅唤醒/对话显示大脸；启动与待机都不显示
        if (idle_info_ != nullptr) {
            if (idle) lv_obj_clear_flag(idle_info_, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_add_flag(idle_info_, LV_OBJ_FLAG_HIDDEN);
        }
        // 待机隐藏底层中央小圆脸、居中状态文字与"登录服务器..."残留（保留顶栏 WiFi/电池图标）；
        // 启动/配网/激活/通知时露出底层启动界面与状态提示。
        if (content_ != nullptr) {
            if (idle) lv_obj_add_flag(content_, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_clear_flag(content_, LV_OBJ_FLAG_HIDDEN);
        }
        if (status_label_ != nullptr) {
            if (idle) {
                lv_label_set_text(status_label_, "");
                lv_obj_add_flag(status_label_, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_clear_flag(status_label_, LV_OBJ_FLAG_HIDDEN);
            }
        }
        // 系统启动完成（激活/升级结束进入待机）：顶栏短暂提示"已就绪"2.5 秒后自动消失，
        // 随后停在待机界面，不再显示"登录服务器..."。
        if (idle && !boot_ready_shown_ &&
            (prev_state == kDeviceStateActivating || prev_state == kDeviceStateUpgrading)) {
            boot_ready_shown_ = true;
            if (notification_label_ != nullptr) {
                lv_label_set_text(notification_label_, "已就绪");
                lv_obj_clear_flag(notification_label_, LV_OBJ_FLAG_HIDDEN);
                if (notification_timer_ != nullptr) {
                    esp_timer_stop(notification_timer_);
                    esp_timer_start_once(notification_timer_, 2500 * 1000);
                }
            }
        }
    }

    if (idle) {
        // 待机：刷新左列日期/星期与右列时间/电量（按需重绘）
        UpdateIdleInfo();
        return;
    }

    if (!face) {
        // 启动/配网/激活/升级/通知：保持原生启动与提示界面，不绘制大脸
        return;
    }

    // 唤醒/连接/聆听/说话：全屏大脸 + 右上角电量百分比
    UpdateFaceBattery();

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
        default:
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
    lv_obj_set_pos(mouth_, (width_ - mouth_w) / 2, 52 - mouth_h / 2);
}
