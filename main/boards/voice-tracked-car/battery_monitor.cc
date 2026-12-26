#include "battery_monitor.h"
#include "motor_controller.h"
#include <esp_log.h>
#include <esp_timer.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <algorithm>
#include <cstdlib>

#define TAG "BatteryMonitor"

// 2S 18650 串联（2×3.7V 标称 / 8.40V 满电）典型电压-电量曲线。
// 18650 放电平台较平，电压法估算误差约 ±10~15%，用于粗略电量与低电量提醒。
struct BatteryPoint {
    float voltage;
    uint8_t percent;
};
static const BatteryPoint kCurve[] = {
    {6.40f, 0}, {6.60f, 0}, {6.80f, 5}, {7.00f, 10}, {7.20f, 18},
    {7.40f, 30}, {7.60f, 45}, {7.80f, 60}, {8.00f, 75}, {8.20f, 90}, {8.40f, 100},
};

BatteryMonitor& BatteryMonitor::GetInstance() {
    static BatteryMonitor instance;
    return instance;
}

uint8_t BatteryMonitor::VoltageToLevel(float v) {
    const int n = sizeof(kCurve) / sizeof(kCurve[0]);
    if (v <= kCurve[0].voltage) return 0;
    if (v >= kCurve[n - 1].voltage) return 100;
    for (int i = 0; i < n - 1; ++i) {
        if (v >= kCurve[i].voltage && v <= kCurve[i + 1].voltage) {
            float ratio = (v - kCurve[i].voltage) / (kCurve[i + 1].voltage - kCurve[i].voltage);
            return (uint8_t)(kCurve[i].percent + ratio * (kCurve[i + 1].percent - kCurve[i].percent) + 0.5f);
        }
    }
    return 0;
}

void BatteryMonitor::Initialize() {
    if (initialized_) return;

    if (refresh_mutex_ == nullptr) {
        refresh_mutex_ = xSemaphoreCreateMutex();
    }

    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = BATTERY_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    if (adc_oneshot_new_unit(&init_config, &adc_handle_) != ESP_OK) {
        ESP_LOGE(TAG, "ADC1 初始化失败");
        return;
    }
    adc_oneshot_chan_cfg_t chan_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_oneshot_config_channel(adc_handle_, BATTERY_ADC_CHANNEL, &chan_config) != ESP_OK) {
        ESP_LOGE(TAG, "ADC1 通道配置失败");
        return;
    }

    // 充电检测脚：内部下拉，插充电器才为高；未焊检测线时保持低，由电压趋势兜底
    gpio_config_t chg_cfg = {};
    chg_cfg.pin_bit_mask = 1ULL << BATTERY_CHARGING_GPIO;
    chg_cfg.mode = GPIO_MODE_INPUT;
    chg_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    chg_cfg.pull_down_en = GPIO_PULLDOWN_ENABLE;
    chg_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&chg_cfg);

    initialized_ = true;
    last_update_us_ = 0;
    Refresh();
    ESP_LOGI(TAG, "电池监测就绪: ADC1_CH%d, 分压 %.0fk/%.0fk, 充电脚 GPIO%d, %.2fV / %u%%",
             BATTERY_ADC_CHANNEL,
             BATTERY_DIVIDER_UP / 1000.0f, BATTERY_DIVIDER_DOWN / 1000.0f,
             static_cast<int>(BATTERY_CHARGING_GPIO),
             (double)voltage_, (unsigned)level_);
}

void BatteryMonitor::Refresh() {
    if (!initialized_ || adc_handle_ == nullptr || refresh_mutex_ == nullptr) return;

    // 非阻塞互斥：LVGL 80ms 定时器、框架电量上报、语音工具可能同时进入 Refresh()，
    // 而 adc_oneshot_read 与滤波状态不是线程安全的；并发时直接跳过本次刷新（2 秒后再采）。
    if (xSemaphoreTake(refresh_mutex_, 0) != pdTRUE) return;
    struct RefreshGuard {
        SemaphoreHandle_t m;
        ~RefreshGuard() { if (m != nullptr) xSemaphoreGive(m); }
    } guard{refresh_mutex_};

    int64_t now = esp_timer_get_time();
    if (last_update_us_ != 0 && (now - last_update_us_) < 2000000LL) return;  // 2 秒采样一次
    last_update_us_ = now;

    const int kSamples = 16;
    int samples[kSamples];
    int valid = 0;
    for (int i = 0; i < kSamples; ++i) {
        int v = 0;
        if (adc_oneshot_read(adc_handle_, BATTERY_ADC_CHANNEL, &v) != ESP_OK) continue;
        if (i >= 2) samples[valid++] = v;   // 丢弃前 2 次，避开采样电容切换瞬态
    }
    if (valid < 5) return;
    std::sort(samples, samples + valid);
    // 中值截尾均值：剔除电机/舵机带来的尖峰毛刺
    int lo = valid / 5, hi = valid - lo;
    int raw = 0;
    for (int i = lo; i < hi; ++i) raw += samples[i];
    int count = hi - lo;

    // 12bit 满量程 4095 对应 3.3V；乘回分压比得到电池端电压
    float adc_v = (raw / (float)count) * (3.3f / 4095.0f) * BATTERY_ADC_CAL_FACTOR;
    float bat_v = adc_v * (BATTERY_DIVIDER_UP + BATTERY_DIVIDER_DOWN) / BATTERY_DIVIDER_DOWN;
    if (bat_v < 4.0f || bat_v > 10.0f) return;  // 明显异常值丢弃

    // 强平滑：2 秒采样、0.88/0.12 指数滤波（时间常数约 16 秒），电网波动不再直接反映到百分比
    float smoothed = (voltage_ < 5.0f) ? bat_v : (voltage_ * 0.88f + bat_v * 0.12f);
    voltage_ = smoothed;

    bool pin_charging = (gpio_get_level(BATTERY_CHARGING_GPIO) == 1);
    // 电机/舵机动作期间母线会有动态压降：冻结百分比与低电量判定，只用硬件脚判断充电
    if (MotorController::GetInstance().IsActive()) {
        prev_sample_v_ = 0.0f;
        rise_streak_ = 0;
        fall_streak_ = 0;
        charging_ = pin_charging;
        if (charging_) { low_ = false; logged_low_ = false; }
        return;
    }

    // 百分比慢跟随 + 滞回：目标差 ≥3% 且连续 2 次同向才调整，每次最多 2%，避免 1% 来回跳
    uint8_t target = VoltageToLevel(smoothed);
    int diff = (int)target - (int)level_;
    if (diff >= 3 || diff <= -3) {
        int dir = (diff > 0) ? 1 : -1;
        if (dir == level_dir_) level_streak_++;
        else { level_dir_ = dir; level_streak_ = 1; }
        if (level_streak_ >= 2) {
            int step = std::min(std::abs(diff), 2);
            level_ = (uint8_t)std::clamp((int)level_ + dir * step, 0, 100);
            level_streak_ = 0;
        }
    } else {
        level_dir_ = 0;
        level_streak_ = 0;
    }

    // 充电判定：充电检测脚优先；未焊该线时按电池电压连续上升趋势兜底
    if (prev_sample_v_ > 5.0f) {
        float delta = bat_v - prev_sample_v_;
        if (delta > 0.025f) {
            rise_streak_++;
            fall_streak_ = 0;
            last_rise_us_ = now;
        } else if (delta < -0.015f) {
            fall_streak_++;
            rise_streak_ = 0;
        } else {
            rise_streak_ = 0;
            fall_streak_ = 0;
        }
    }
    prev_sample_v_ = bat_v;
    bool trend_charging = (rise_streak_ >= 2) ||
                          (charging_ && fall_streak_ == 0 && (now - last_rise_us_) < 60000000LL);
    charging_ = pin_charging || trend_charging;

    // 充电中不报低电量，避免边充边弹"电量低，请充电"
    if (charging_) {
        low_ = false;
        logged_low_ = false;
    } else {
        // 低电量滞回：低于阈值触发，回升到释放电压才解除，避免临界点反复播报
        if (!low_ && smoothed < BATTERY_LOW_VOLTAGE_V) low_ = true;
        else if (low_ && smoothed > BATTERY_LOW_RELEASE_V) low_ = false;

        if (low_ && !logged_low_) {
            logged_low_ = true;
            ESP_LOGW(TAG, "电量低: %.2fV (%u%%)，请充电", (double)smoothed, (unsigned)level_);
        } else if (!low_ && logged_low_) {
            logged_low_ = false;
        }
    }
}

uint8_t BatteryMonitor::GetLevel() {
    Refresh();
    return level_;
}

float BatteryMonitor::GetVoltage() {
    Refresh();
    return voltage_;
}

bool BatteryMonitor::IsLow() {
    Refresh();
    return low_;
}

bool BatteryMonitor::IsCharging() {
    Refresh();
    return charging_;
}
