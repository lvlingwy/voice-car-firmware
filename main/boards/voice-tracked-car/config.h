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
 *  机械形态：左动力轮 + 右动力轮 + 后方万向轮（两轮差速转向，万向轮只做支撑随动）
 *  电机驱动：TC1508A 双路 H 桥（迷你 L298N，逻辑与 L9110S 兼容）+ 两个 N20 减速电机
 *            电池 2 串 8.4V 直连 TC1508A（按模块商家标称 2~10V 宽压规格），
 *            靠软件限幅保护 5V 电机；详见下方电机驱动章节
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
//  电机驱动：TC1508A 双路 H 桥（迷你 L298N）+ 两个 N20 减速电机
// ============================================================================
//  TC1508A 是双通道 MOS 全桥驱动（SOP-16），逻辑与 L9110S 完全一致：
//  每个电机两根控制线，交叉电平决定正反转，PWM 叠加在有效线上调速。
//  每路连续 1.8A / 峰值 2.5A，导通电阻约 1.6Ω。
//
//  【供电决策 —— 电池 2 串 8.4V 直连驱动板（用户 2026-12-15 拍板）】
//  原厂 datasheet 标 2.4~7.2V（绝对最大 7.6V），但模块商家与海外同款成品板
//  标 2~10V，实物板用 16V/100µF 电容（宽压设计旁证）。按 10V 宽压规格直连：
//  电池 8.4V → TC1508A 的 VM/VDD，不再加电机降压板。
//  实测若芯片温升过高（烫手），换回 L9110S 即可 —— 引脚与控制逻辑完全兼容，
//  本固件无需任何改动。
//  电机路直连电池、逻辑路经 MP1584EN 降 5V，两路分开供电（防电机拉塌电压），
//  但全系统必须共地。
//
//  【软件限幅 —— 保护 5V 电机】
//  N20 额定 5V、上限 6V，1.5V→24rpm、6V→96rpm（约 16rpm/V）。
//  MOTOR_MAX_DUTY=600 => 满占空比 600/1023=58.7%。
//   · 直连 8.4V 时：电机等效 8.4V×58.7% ≈ 4.93V（≤额定 5V），约 79rpm，
//     43mm 轮约 17.8cm/s，桌面动作幅度合适；
//   · 换回 L9110S 且降压 5V 时：等效 2.93V → 约 47rpm → 约 10.6cm/s，同样可用。
//  上层动画的速度值统一用 ±MOTOR_MAX_DUTY 表示满幅，改这个值只改绝对速度，
//  不改变动作的相对节奏（前进/后退/左右转的比例都不变）。
#define MOTOR_MAX_DUTY         600

// 引脚对齐原 L9110S 布局 GPIO12/13/14/21，避开 strapping/USB/PSRAM/音频脚
#define MOTOR_LF_GPIO   GPIO_NUM_12   // 左电机 INA
#define MOTOR_LB_GPIO   GPIO_NUM_13   // 左电机 INB
#define MOTOR_RF_GPIO   GPIO_NUM_14   // 右电机 INC
#define MOTOR_RB_GPIO   GPIO_NUM_21   // 右电机 IND

// PWM 参数：TC1508A 支持最高 50kHz；5kHz 对 N20 调速平滑、啸叫小，10 位分辨率
#define MOTOR_PWM_FREQ_HZ      5000
#define MOTOR_PWM_RESOLUTION   LEDC_TIMER_10_BIT

// ============================================================================
//  网络摄像头（ESP32-CAM 从机，运行 CameraWebServer）
// ============================================================================
//  从机单独供电、连同一个家里 WiFi；在 CameraWebServer 网页里能看到它的 IP。
//  把下面的 IP 换成你摄像头板实际分到的 IP 即可，主控通过局域网取单帧 JPEG。
//  CameraWebServer 的 /capture 端点返回单帧 JPEG。
//  注意：请从机保持免密访问（部分例程默认账号 admin/密码 admin，需关闭）。
#define NETWORK_CAMERA_URL  "http://192.168.1.50/capture"

// 摄像头板横着装时画面会歪 90°。这里设默认顺时针旋转角度（0/90/180/270）。
// 只是"出厂默认值"——装机后可喊"把图像转正"让小智现场调，角度存入 NVS 掉电保存，
// 语音设置优先于本宏。判断方法：画面里物体倒向左→用90；倒向右→用270；完全颠倒→用180；正常→0。
// OV2640 硬件无 90° 旋转能力，本方案在主控侧解码-旋转-重编码实现，从机固件无需改。
#define CAMERA_ROTATION_DEFAULT  90

// 如果无法改板子 IP，也可在路由器里给摄像头板绑定固定 IP（DHCP 静态分配），
// 避免重启后 IP 变化导致取图失败。

#endif // _BOARD_CONFIG_H_
