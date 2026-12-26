#ifndef _BATTERY_MONITOR_H_
#define _BATTERY_MONITOR_H_

#include <cstdint>
#include <esp_adc/adc_oneshot.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "config.h"

// 2S 18650 串联电池电量监测（电阻分压 + ADC1）
// 采样点：总开关 K1 之后、两路 5V/4A 降压之前的 8.4V 母线
// 分压：BATTERY_DIVIDER_UP(100k) 上拉、BATTERY_DIVIDER_DOWN(47k) 下拉，ADC 节点并 0.1uF 到 GND
// 主控脚：GPIO2 = ADC1_CH1（WiFi 工作时 ADC2 不可用，必须用 ADC1）
class BatteryMonitor {
public:
    static BatteryMonitor& GetInstance();

    void Initialize();
    uint8_t GetLevel();       // 真实电量百分比 0~100
    float GetVoltage();       // 电池侧电压（V）
    bool IsLow();             // 低于 BATTERY_LOW_VOLTAGE_V 且未回差释放
    bool IsCharging();        // 充电检测脚为高或电池电压连续上升
    bool IsReady() const { return initialized_; }

private:
    BatteryMonitor() = default;
    BatteryMonitor(const BatteryMonitor&) = delete;
    BatteryMonitor& operator=(const BatteryMonitor&) = delete;

    adc_oneshot_unit_handle_t adc_handle_ = nullptr;
    SemaphoreHandle_t refresh_mutex_ = nullptr;   // 保护 ADC 采样与全部滤波状态，防止 LVGL/主循环并发刷新
    volatile bool initialized_ = false;
    volatile float voltage_ = 8.4f;
    volatile uint8_t level_ = 100;
    volatile bool low_ = false;
    volatile bool charging_ = false;
    float prev_sample_v_ = 0.0f;
    int rise_streak_ = 0;
    int fall_streak_ = 0;
    int level_streak_ = 0;        // 百分比同向变化确认计数（滞回防抖）
    int level_dir_ = 0;           // 上次百分比变化方向：-1 降 / +1 升
    volatile int64_t last_update_us_ = 0;
    volatile int64_t last_rise_us_ = 0;
    bool logged_low_ = false;

    void Refresh();
    static uint8_t VoltageToLevel(float v);
};

#endif // _BATTERY_MONITOR_H_
