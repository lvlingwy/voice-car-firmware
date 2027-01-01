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
//  网络摄像头（ESP32-CAM 从机，运行 CameraWebServer）
// ============================================================================
//  从机单独供电、连同一个家里 WiFi；在 CameraWebServer 网页里能看到它的 IP。
//  把下面的 IP 换成你摄像头板实际分到的 IP 即可，主控通过局域网取单帧 JPEG。
//  CameraWebServer 的 /capture 端点返回单帧 JPEG。
//  注意：请从机保持免密访问（部分例程默认账号 admin/密码 admin，需关闭）。
#define NETWORK_CAMERA_URL  "http://192.168.10.110/capture"

// 如果无法改板子 IP，也可在路由器里给摄像头板绑定固定 IP（DHCP 静态分配），
// 避免重启后 IP 变化导致取图失败。

#endif // _BOARD_CONFIG_H_
