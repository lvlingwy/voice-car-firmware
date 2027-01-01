#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

/*
 * ============================================================================
 *  桌面双轮语音机器人 (voice-tracked-car) 板卡配置
 * ============================================================================
 *  适配：智赞 ESP32-S3-N16R8 DevKitC-1 (16MB Flash + 8MB PSRAM)
 *  参考：nuyoah(qebabe) DIY 桌面双轮机器人 qebabe-xiaoche 方案
 *
 *  机械形态：左侧一个 N20 减速电机 + 右侧一个 N20 减速电机 + 后方万向轮
 *            （两轮差速转向，万向轮只做支撑随动，不驱动）
 *  电机驱动：L9110S 双路（每个电机两根线：正转/反转，交叉接法实现正反转+PWM调速）
 *
 *  【重要】音频与 OLED 引脚完全沿用虾哥官方"面包板 WiFi 版"默认接线。
 *  如果你现在的面包板已经是按官方教程接的，这部分一个字都不用改。
 * ============================================================================
 */

// ---------- 音频采样率 ----------
#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 24000

// 使用 Simplex 模式（麦克风与功放分开 I2S 引脚，面包板标准方案）
#define AUDIO_I2S_METHOD_SIMPLEX

#ifdef AUDIO_I2S_METHOD_SIMPLEX
// INMP441 数字麦克风（I2S 输入）
#define AUDIO_I2S_MIC_GPIO_WS   GPIO_NUM_4    // LRCK
#define AUDIO_I2S_MIC_GPIO_SCK  GPIO_NUM_5    // BCLK
#define AUDIO_I2S_MIC_GPIO_DIN  GPIO_NUM_6    // SD / DOUT
// MAX98357A 功放（I2S 输出）
#define AUDIO_I2S_SPK_GPIO_DOUT GPIO_NUM_7    // DIN
#define AUDIO_I2S_SPK_GPIO_BCLK GPIO_NUM_15   // BCLK
#define AUDIO_I2S_SPK_GPIO_LRCK GPIO_NUM_16   // LRC
#else
#define AUDIO_I2S_GPIO_WS   GPIO_NUM_4
#define AUDIO_I2S_GPIO_BCLK GPIO_NUM_5
#define AUDIO_I2S_GPIO_DIN  GPIO_NUM_6
#define AUDIO_I2S_GPIO_DOUT GPIO_NUM_7
#endif

// ---------- 按键与 LED（沿用默认） ----------
#define BUILTIN_LED_GPIO        GPIO_NUM_48
#define BOOT_BUTTON_GPIO        GPIO_NUM_0
#define TOUCH_BUTTON_GPIO       GPIO_NUM_47
#define VOLUME_UP_BUTTON_GPIO   GPIO_NUM_40
#define VOLUME_DOWN_BUTTON_GPIO GPIO_NUM_39

// ---------- OLED 0.96" 128x64 (SSD1315/SSD1306, I2C) ----------
// SSD1315 与 SSD1306 寄存器兼容，用 SSD1306 驱动即可，I2C 地址 0x3C
#define DISPLAY_SDA_PIN GPIO_NUM_41
#define DISPLAY_SCL_PIN GPIO_NUM_42
#define DISPLAY_WIDTH   128
#define DISPLAY_HEIGHT  64
#define DISPLAY_MIRROR_X true
#define DISPLAY_MIRROR_Y true

// ============================================================================
//  电机驱动 TC1508A 双路 H 桥 —— 左轮 + 右轮 N20 减速电机（差速转向）
//  实机线序（2026-12-24 校正）：GPIO14/21 = 左轮 INC/IND，GPIO12/13 = 右轮 INA/INB
// ============================================================================
#define MOTOR_LF_GPIO   GPIO_NUM_14   // 左电机 INC（实物左轮正）
#define MOTOR_LB_GPIO   GPIO_NUM_21   // 左电机 IND（实物左轮反）
#define MOTOR_RF_GPIO   GPIO_NUM_12   // 右电机 INA（实物右轮正）
#define MOTOR_RB_GPIO   GPIO_NUM_13   // 右电机 INB（实物右轮反）

// PWM 参数：5kHz（与 qebabe 一致，N20 调速平滑、啸叫小），10 位分辨率
#define MOTOR_PWM_FREQ_HZ      5000
#define MOTOR_PWM_RESOLUTION   LEDC_TIMER_10_BIT

// 满占空比 1000/1023=97.8%，5V N20 供电下接近满速（2026-12-21 校正）
#define MOTOR_MAX_DUTY         1000
// 左轮机械略慢，驱动层按此比例补偿
#define MOTOR_LEFT_TRIM_PCT    115

// ============================================================================
//  主控本地双臂 SG90 舵机（2026-12-31 从 ESP32-CAM 从机迁移）
//  左臂信号 -> GPIO17，右臂信号 -> GPIO18；LEDC_TIMER_1 + CHANNEL_4/5，
//  与电机（TIMER_0 / CH0~3）完全隔离，50Hz / 13bit（约 0.11°/级）。
//  【电源要点】舵机电源接电机/舵机那一路 5V/4A（绝不从主控板 5V 脚取电），
//  在舵机电源入口就近并 1000µF 电解 + 0.1µF 陶瓷储能去耦，与主控单点共地；
//  信号线串 100~330Ω 并远离电机线，抑制 SG90 启动/堵转瞬态拉塌主控电压。
// ============================================================================
#define ARM_SERVO_LEFT_GPIO     GPIO_NUM_17
#define ARM_SERVO_RIGHT_GPIO    GPIO_NUM_18
#define ARM_SERVO_TIMER         LEDC_TIMER_1
#define ARM_SERVO_LEFT_CHANNEL  LEDC_CHANNEL_4
#define ARM_SERVO_RIGHT_CHANNEL LEDC_CHANNEL_5
#define ARM_SERVO_FREQ_HZ       50
#define ARM_SERVO_RESOLUTION    LEDC_TIMER_13_BIT
#define ARM_SERVO_MIN_US        500     // 0° 脉宽
#define ARM_SERVO_MAX_US        2400    // 180° 脉宽
#define ARM_SERVO_LIMIT_MIN     10      // 软件限幅，防机械顶死
#define ARM_SERVO_LIMIT_MAX     170
#define ARM_SERVO_STEP_MS       20      // 普通姿态：20ms/4° ≈ 200°/s
#define ARM_SERVO_STEP_DEG      4
#define ARM_ANIM_STEP_DEG       5       // 动画播放：20ms/5° ≈ 250°/s

// ============================================================================
//  网络摄像头（ESP32-CAM 从机，运行 CameraWebServer）
// ============================================================================
//  从机单独供电、连同一个家里 WiFi；在 CameraWebServer 网页里能看到它的 IP。
//  把下面的 IP 换成你摄像头板实际分到的 IP 即可，主控通过局域网取单帧 JPEG。
//  CameraWebServer 的 /capture 端点返回单帧 JPEG。
//  注意：请从机保持免密访问（部分例程默认账号 admin/密码 admin，需关闭）。
#define NETWORK_CAMERA_URL  "http://192.168.10.110/capture"

// 如果无法改板子 IP，也可在路由器里给摄像头板绑定固定 IP（DHCP 静态分配），
// 避免重启后 IP 变化导致取图失败。

// ============================================================================
//  电池电量监测（2S 18650 串联，8.4V 满电）
// ============================================================================
//  采样点：总开关 K1 之后、两路 5V/4A 降压之前的 8.4V 母线（绝不能接降压后 5V）
//  分压：R1=10k 上拉到 8.4V，R2=4.7k 下拉到 GND（与 100k/47k 分压比相同，固件宏无需改）
//  滤波：ADC 节点并 10µF + 0.1µF 到 GND（RC 低通，抑制电机/舵机启动瞬态）；走线远离电机电源线
//  主控脚：GPIO2 = ADC1_CH1（开 WiFi 后 ADC2 不可用，必须用 ADC1）
//  满电 8.40V → 2.69V，亏电 6.60V → 2.11V，分压静态电流约 0.57mA
//  若万用表实测有偏差，调 BATTERY_ADC_CAL_FACTOR 校准（2026-12-26 实测：8.03V/ADC 2.58V 显示 62%，校准 1.026）
#define BATTERY_ADC_UNIT        ADC_UNIT_1
#define BATTERY_ADC_CHANNEL     ADC_CHANNEL_1       // GPIO2
#define BATTERY_DIVIDER_UP      100000.0f
#define BATTERY_DIVIDER_DOWN    47000.0f
#define BATTERY_ADC_CAL_FACTOR  1.026f
#define BATTERY_LOW_VOLTAGE_V   6.90f               // 约 12%，触发低电量弹窗 + 语音提醒
#define BATTERY_LOW_RELEASE_V   7.10f               // 回差，防止临界点反复播报

// 充电检测脚：接 2S Type-C 充电板的 USB-C 输入 5V（经 10k/10k 分压为 2.5V），
// 与系统共地、内部下拉；插入充电器时为高电平，拔掉为低电平。
// 未焊这根线时固件按电池电压上升趋势兜底判断，充满静置状态不显示充电图标。
#define BATTERY_CHARGING_GPIO   GPIO_NUM_8

#endif // _BOARD_CONFIG_H_
