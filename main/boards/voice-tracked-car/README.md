# voice-tracked-car 桌面双轮语音机器人板卡

基于 xiaozhi-esp32 官方 `bread-compact-wifi` 板卡改造，参考 nuyoah(qebabe) 桌面双轮机器人方案，
新增 L9110S 双路电机驱动与 MCP 控制工具。

## 适配硬件
- 主控：ESP32-S3（16MB Flash + 8MB PSRAM，如智赞 N16R8 DevKitC-1）
- 音频：INMP441 (I2S) + MAX98357A (I2S)，沿用官方面包板接线
- 显示：0.96" OLED 128x64，SSD1315/SSD1306（I2C，寄存器兼容）
- 机械：左 N20 减速电机 + 右 N20 减速电机 + 后方万向轮（两轮差速，万向轮随动支撑）
- 电机驱动：L9110S 双路 H 桥（每电机两根线交叉电平控制正反转 + PWM 调速）
- 供电：2×18650 串联 7.4V，降压板单独给 ESP32 供电，必须共地

## 源码变更
本板卡需要配合源码中另外两处改动（已在当前副本中完成）：
1. `main/Kconfig.projbuild` 新增 `BOARD_TYPE_VOICE_TRACKED_CAR` 选项
2. `main/CMakeLists.txt` 新增 `elseif(CONFIG_BOARD_TYPE_VOICE_TRACKED_CAR)` 分支映射到本目录

## 引脚（对齐 qebabe-xiaoche）
见 `config.h`。音频/OLED 与官方面包板完全一致，电机新增 4 脚：
- 左电机：LF=GPIO12, LB=GPIO13（接 L9110S 的 IA1/IA2）
- 右电机：RF=GPIO14, RB=GPIO21（接 L9110S 的 IB1/IB2）
- PWM：5kHz，10 位分辨率；MOTOR_MAX_DUTY=700（桌面场景保守起步防倾倒）

## MCP 工具
| 工具 | 功能 |
|------|------|
| `self.car.move` | 前进/后退/左转/右转，带速度与时长参数 |
| `self.car.stop` | 立即停车（清空动作队列，喊停即停） |
| `self.car.status` | 查询运动状态与拟人联动开关 |
| `self.car.reaction` | 开启/关闭拟人联动（enable=true/false，默认开） |
| `self.car.emotion` | 情绪/舞蹈/唤醒（happy/sad/angry/curious/love/shy/dance/wakeup） |

自定义工具注册在板卡的 `InitializeTools()` 中（新版小智要求），电机动作由独立 FreeRTOS 任务播放，
不阻塞语音通信线程（相比 qebabe 阻塞式方案，喊"停车"可立即响应）。

## 网络摄像头（ESP32-CAM 从机，新增）
摄像头不接主控，改用独立的 ESP32-CAM（OV2640，运行 Arduino CameraWebServer 例程），
两板连同一个家里 WiFi。主控通过 `network_camera.h/.cc` 实现小智的 `Camera` 接口：
- `Capture()`：HTTP GET `http://<摄像头IP>/capture` 取单帧 JPEG 存内存
- `Explain()`：复用官方协议把 JPEG multipart POST 到云端视觉服务
- `GetCamera()` 返回该对象后，小智**自动注册** `self.camera.take_photo`（无需改官方代码）

配置：默认 URL 在 `config.h` 的 `NETWORK_CAMERA_URL`（改摄像头板 IP）。运行时可用
`self.car.set_camera_url(url)` 语音更换，存入 NVS 免重编译。摄像头板需**关闭 HTTP 认证**。

## 对话状态拟人联动（新增）
独立低优先级任务每 150ms 轮询 `Application::GetInstance().GetDeviceState()`（public 原子读，零侵入官方核心代码），
仅在状态**变化边沿**触发一次微动作（约 20% 占空比，桌面原地小幅晃动不会乱跑）：
- `kDeviceStateListening`（聆听）→ 温柔左右摆动
- `kDeviceStateSpeaking`（说话）→ 前倾一下再回正
- `kDeviceStateConnecting`（思考/连接）→ 轻微左右晃
- `kDeviceStateIdle` → 回正停止；配网/升级/激活等状态不联动

防抢动作：外部 MCP 动作（move/emotion）执行期间自动抑制联动（有符号 tick 差值判断，可抗回绕）。
可用 `self.car.reaction` 工具语音关闭（用户说"别乱动/安静点"）。

## 编译
```
idf.py menuconfig   # Xiaozhi Assistant -> Board Type -> Voice Tracked Car
idf.py build
idf.py -p COMx flash monitor
```

基于 commit `2aadcea` 的 MCP API（McpServer::AddTool / Property / ReturnValue）。
参考仓库：https://github.com/qebabe/xiaozhi-esp32 （板卡 qebabe-xiaoche）
