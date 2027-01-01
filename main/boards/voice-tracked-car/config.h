#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>
#include <esp_adc/adc_oneshot.h>

/*
 * ============================================================================
 *  桌面双轮语音机器人 (voice-tracked-car) 板卡配置
 * ============================================================================
 *  适配：智赞 ESP32-S3-N16R8 DevKitC-1 (16MB Flash + 8MB PSRAM)
 *  参考：nuyoah(qebabe) DIY 桌面双轮机器人 qebabe-xiaoche 方案
 *
 *  机械形态：左动力轮 + 右动力轮 + 后方万向轮（两轮差速转向，万向轮只做支撑随动）
 *  电机驱动：TC1508A 双路 H 桥（迷你 L298N，逻辑与 L9110S 兼容）+ 两个 N20 减速电机
 *            5V 供电（第二路 DC-DC 降压，与舵机同路），N20 额定 5V 满速运行；
 *            详见下方电机驱动章节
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
//  【供电决策 —— 5V 供电（用户 2026-12-21 更新）】
//  电池 2 串 8.4V → 第二路 DC-DC 降压到 5V → TC1508A 的 VM/VDD 与两个 N20。
//  N20 额定就是 5V，5V 供电即满额定电压，彻底消除过压烧电机隐患，
//  且转速不再随电池电量波动（满电/亏电都是 5V）。
//  电机+舵机一路（5V/4A）、主控+功放+ESP32-CAM 一路（5V/4A），两路分开供电，
//  防止电机/舵机启动瞬间拉塌逻辑侧电压；但全系统必须共地。
//
//  【软件限幅 —— 满速运行，仅留微小余量】
//  N20 额定 5V、上限 6V，1.5V→24rpm、6V→96rpm（约 16rpm/V）。
//  MOTOR_MAX_DUTY=1000 => 满占空比 1000/1023=97.8%。
//   · 5V 供电时：电机等效 5V×97.8% ≈ 4.89V（额定 5V，留 2.2% 余量），
//     约 78rpm，43mm 轮约 17.6cm/s，接近满速且不过压；
//   · 取 1000 而非 1023 是为了在满占空比下仍留一丝余量，避免极限工况。
//  上层动画的速度值统一用 ±MOTOR_MAX_DUTY 表示满幅，改这个值只改绝对速度，
//  不改变动作的相对节奏（前进/后退/左右转的比例都不变）。
#define MOTOR_MAX_DUTY         1000

// 引脚对齐原 L9110S 布局 GPIO12/13/14/21，避开 strapping/USB/PSRAM/音频脚
// 【2026-12-24 实机校正】实物左轮接在 TC1508A 的 INC/IND(14/21)，右轮接在 INA/INB(12/13)，
// 与最初约定左右相反，故按实物交换左右宏，使"左转/右转"与实际一致。
#define MOTOR_LF_GPIO   GPIO_NUM_14   // 左电机 INC（实物左轮正）
#define MOTOR_LB_GPIO   GPIO_NUM_21   // 左电机 IND（实物左轮反）
#define MOTOR_RF_GPIO   GPIO_NUM_12   // 右电机 INA（实物右轮正）
#define MOTOR_RB_GPIO   GPIO_NUM_13   // 右电机 INB（实物右轮反）

// 左轮机械阻力略大、同占空比下比右轮慢，前进会向左偏；给左轮加占空比补偿。
// 115 = +15%（如仍偏左可加大到 120~125，如偏右则减小到 105~110）
#define MOTOR_LEFT_TRIM_PCT  115

// PWM 参数：TC1508A 支持最高 50kHz；5kHz 对 N20 调速平滑、啸叫小，10 位分辨率
#define MOTOR_PWM_FREQ_HZ      5000
#define MOTOR_PWM_RESOLUTION   LEDC_TIMER_10_BIT

// ============================================================================
//  双臂舵机（2×SG90，2026-12-31 从 ESP32-CAM 从机迁移到主控）
// ============================================================================
//  左臂信号 -> GPIO17，右臂信号 -> GPIO18；LEDC_TIMER_1 + CHANNEL_4/5，
//  与电机（TIMER_0 / CH0~3）完全隔离，50Hz / 13bit（约 0.11°/级）。
//  【电源要点】舵机电源接电机/舵机那一路 5V/4A（绝不从主控板 5V 脚取电），
//  在舵机电源入口就近并 1000µF 电解 + 0.1µF 陶瓷储能去耦，与主控单点共地；
//  信号线串 100~330Ω 并远离电机线，抑制 SG90 启动/堵转瞬态拉塌主控电压。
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

// 对话状态切换时是否联动从机双臂动画（听/说/想/回中）/ 并触发轮子微动作回调。
// 0 = 关闭状态联动，仅保留显式"抬手/挥手/情绪"动作：
//   排查重启/从机发烫时的降载档——每次听/说/想切换都不再让两只 SG90 来回摆动，
//   既砍掉舵机堵转/启动电流尖峰，也大幅减少主控→从机的 HTTP 请求。
// 恢复对照第 1 步（2026-12-26）：只恢复双臂联动=1，轮子联动仍保持 0，隔夜稳定无重启；
// 恢复对照第 2 步（2026-12-27）：再打开 STATE_WHEEL_REACTIONS=1，恢复全部状态拟人联动。
#define STATE_ARM_ANIMATIONS   1

// 对话状态切换时是否让底盘两轮做“聆听轻摆/说话前倾/连接轻晃”的拟人微动作。
// 0 = 关闭（排查重启/省电档）：状态切换完全不驱动电机，只有显式 move/emotion/head_turn 才动轮子。
// 恢复对照第 2 步：打开=1，与双臂联动一并恢复。
#define STATE_WHEEL_REACTIONS  1

// ============================================================================
//  网络摄像头（ESP32-CAM 从机，纯视频服务）
// ============================================================================
//  架构调整（2027-01-01）：眼睛功能移交边缘盒子（UDP :8889），主控只负责音频、
//  运动与双臂，不再向小智暴露 Camera/云端视觉，从根源上杜绝 /capture 阻塞、
//  主控侧 JPEG 解码旋转的内存峰值、云端 429 与摄像头相关重启。
//  设 1 可恢复主控云端视觉（NetworkCamera 已带短超时 + 连续失败熔断）。
#define MAINBOARD_CLOUD_VISION_ENABLED  0

//  边缘盒子视觉问答（眼睛移交盒子，主控只发文本问题、不碰图像）
//  协议：主控 UDP -> 盒子 :8889 "Q,<id>,<question>"，盒子回 "A,<id>,<answer>"
#define VISION_BOX_HOST             "192.168.10.111"
#define VISION_BOX_UDP_PORT         8889
#define VISION_BOX_ASK_TIMEOUT_MS   16000

//  从机单独供电、连同一个家里 WiFi；固定 IP 由路由器绑定。
//  主控仍保留从机主机地址，供 /led 补光灯、/report 状态上报使用。
#define NETWORK_CAMERA_URL  "http://192.168.10.110/capture"

// 主控侧不再做 JPEG 解码-旋转-重编码（那是内存/CPU 峰值与重启的主要诱因）。
// 画面旋转统一由从机网页 CSS 与边缘盒子 config.json 的 rotate 处理。
// 仅当 MAINBOARD_CLOUD_VISION_ENABLED=1 且确需主控旋转时才设为 90/180/270。
#define CAMERA_ROTATION_DEFAULT  0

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
