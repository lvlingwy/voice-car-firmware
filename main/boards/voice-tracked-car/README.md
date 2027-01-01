# voice-tracked-car 桌面双轮语音机器人板卡

ESP32-S3-N16R8 主控板卡，配 ESP32-CAM 纯视频服务从机与边缘盒子视觉服务。架构更新于 2027-01-01：
**主控集中音频与全部运动（电机 + 双臂 + 状态联动），不再承担云端视觉；从机只出 `/stream` 视频，
人脸检测/估距/视觉问答与视觉伺服统一交给边缘盒子（UDP :8889）**。
`config.h: MAINBOARD_CLOUD_VISION_ENABLED=0` 时 `GetCamera()` 返回 `nullptr`，不注册
`self.camera.take_photo`，从根源上杜绝摄像头占流/旋转重编码内存峰值/429 重试引起的无法唤醒与重启。

## 适配硬件
- 主控：ESP32-S3（16MB Flash + 8MB PSRAM，如智赞 N16R8 DevKitC-1）
- 音频：INMP441 (I2S) + MAX98357A (I2S)
- 显示：0.96" OLED 128x64，SSD1315/SSD1306（I2C，寄存器兼容）
- 底盘：左右 N20 减速电机 + 后方万向轮（差速）
- 电机驱动：TC1508A 双路 H 桥，LEDC_TIMER_0 / 通道 0~3
- 双臂：2×SG90，主控 GPIO17（左）/ GPIO18（右），LEDC_TIMER_1 / 通道 4~5 / 50Hz / 13bit；
  信号线串 100~330Ω，舵机电源入口就近并 **1000µF/16V 电解 + 0.1µF 陶瓷** 去耦
- 供电：2×18650 串联 7.4V → 2S 保护板 → 两路 5V/4A 降压板（动力侧含电机+舵机、逻辑侧），单点共地；
  充电检测 GPIO8，电池分压采样 GPIO2（ADC1）
- 从机：ESP32-CAM（OV2640），Arduino 工程见 `ESP32-CAM舵机从机-Arduino工程/CameraServoSlave/CameraServoSlave.ino`

## 源码变更
本板卡需要配合源码中另外两处改动（已在当前副本中完成）：
1. `main/Kconfig.projbuild` 新增 `BOARD_TYPE_VOICE_TRACKED_CAR` 选项
2. `main/CMakeLists.txt` 新增 `elseif(CONFIG_BOARD_TYPE_VOICE_TRACKED_CAR)` 分支映射到本目录

## 引脚（以 `config.h` 为准）
- 右电机：RF=GPIO12, RB=GPIO13；左电机：LF=GPIO14, LB=GPIO21
- 左臂 SG90：GPIO17；右臂 SG90：GPIO18（`ArmServo::SetDuty()` 内对左臂做唯一一次 `180 - lift` 镜像）
- 电池分压：GPIO2；充电检测：GPIO8；补光灯由从机 GPIO4 控制

## 文件分工
| 文件 | 职责 |
|------|------|
| `config.h` | 引脚、电机限幅、双臂 PWM、电池分压与充电检测、摄像头 URL |
| `motor_controller.cc/.h` | TC1508A 差速驱动、非阻塞动作/情绪脚本、对话联动、舞蹈时驱动双臂 |
| `arm_servo.cc/.h` | 主控本地 50Hz 双舵机、20ms 平滑追踪、单次左臂镜像、全套情绪与 11 段舞蹈动画表（零 HTTP） |
| `camera_actions.cc/.h` | 从机代理：`/led?on=` 补光灯、每 2s `GET /report` 状态上报；与 `/capture` 共用总线互斥锁 |
| `network_camera.cc/.h` | 保留的小智 `Camera` 安全实现（默认不暴露）：短超时（取图 2.5s / 上传 6s）、连续失败 3 次熔断 30s、旋转前检查堆空间；6s 限流 + 429 `Retry-After` 退避 |
| `battery_monitor.cc/.h` | 2S 分压采样、滤波与滞回、电机动作期间冻结、充电检测 |
| `face_display.cc/.h` | OLED 启动界面 / 待机日期时间电量 / 唤醒表情 |
| `voice_tracked_car_board.cc` | 板卡主体、MCP 工具注册、2s 状态上报任务 |

## MCP 工具
`self.car.move` / `stop` / `status` / `emotion` / `reaction` / `head_turn` / `arm_action` /
`set_flash` / `face_mode` / `set_camera_url`；`self.camera.take_photo` 仅在
`MAINBOARD_CLOUD_VISION_ENABLED=1` 时由小智自动注册（默认为关闭）。

其中 `arm_action` 直接驱动主控 `ArmServo`，不再经 HTTP 访问从机；从机也不再提供手臂滑块与舞蹈按钮。

## 与 ESP32-CAM 从机的分工
从机只跑六个端点（`/`、`/stream`、`/capture`、`/led`、`/report`、`/status`）：
- `/stream`：MJPEG 10fps / VGA / q18，手机与边缘盒子按需各拉一路，不经云端、不受 429 限制；
  无人请求停帧并 `WiFi.setSleep(true)`。
- `/capture`：保留的单帧接口，主控默认不调用；边缘盒子视觉问答直接复用 `/stream` 最新帧。
- 主控每 2s 通过 `GET /report` 推送电量/充电/对话状态/底盘状态/双臂角度到从机网页；
  超过 8s 无推送时网页显示「主控离线」。

摄像头 IP 默认写在 `config.h` 的 `NETWORK_CAMERA_URL`，也可语音说「把摄像头地址改成 http://<IP>/capture」
通过 `self.car.set_camera_url` 更新并写入 NVS。

## 编译
```
idf.py menuconfig   # Xiaozhi Assistant -> Board Type -> Voice Tracked Car
idf.py build
idf.py -p COMx flash monitor    # 0x0 整包烧录
```
或使用 `python 更新编译固件.py` 走 GitHub Actions 云端编译并下载 `merged-binary.bin`。

基于 commit `2aadcea` 的 MCP API（McpServer::AddTool / Property / ReturnValue）。
参考仓库：https://github.com/qebabe/xiaozhi-esp32 （板卡 qebabe-xiaoche）
