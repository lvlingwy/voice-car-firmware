#include "battery_monitor.h"
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>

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

    initialized_ = true;
    last_update_us_ = 0;
    Refresh();
    ESP_LOGI(TAG, "电池监测就绪: ADC1_CH%d, 分压 %.0fk/%.0fk, %.2fV / %u%%",
             BATTERY_ADC_CHANNEL,
             BATTERY_DIVIDER_UP / 1000.0f, BATTERY_DIVIDER_DOWN / 1000.0f,
             (double)voltage_, (unsigned)level_);
}

void BatteryMonitor::Refresh() {
    if (!initialized_ || adc_handle_ == nullptr) return;

    int64_t now = esp_timer_get_time();
    if (last_update_us_ != 0 && (now - last_update_us_) < 2000000LL) return;  // 2 秒采样一次
    last_update_us_ = now;

    const int kSamples = 16;
    int raw = 0;
    int valid = 0;
    for (int i = 0; i < kSamples; ++i) {
        int v = 0;
        if (adc_oneshot_read(adc_handle_, BATTERY_ADC_CHANNEL, &v) != ESP_OK) continue;
        if (i >= 2) { raw += v; valid++; }   // 丢弃前 2 次，避开采样电容切换瞬态
    }
    if (valid == 0) return;

    // 12bit 满量程 4095 对应 3.3V；乘回分压比得到电池端电压
    float adc_v = (raw / (float)valid) * (3.3f / 4095.0f) * BATTERY_ADC_CAL_FACTOR;
    float bat_v = adc_v * (BATTERY_DIVIDER_UP + BATTERY_DIVIDER_DOWN) / BATTERY_DIVIDER_DOWN;
    if (bat_v < 4.0f || bat_v > 10.0f) return;  // 明显异常值丢弃

    float smoothed = (voltage_ < 5.0f) ? bat_v : (voltage_ * 0.65f + bat_v * 0.35f);
    voltage_ = smoothed;
    level_ = VoltageToLevel(smoothed);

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
