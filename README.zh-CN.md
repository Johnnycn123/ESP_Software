<p align="center"><strong>曼彻斯特大学 &nbsp; · &nbsp; EEEN21000 &nbsp; · &nbsp; 2025–26 学年</strong></p>
<h1 align="center">Group 11 · 自主循迹小车</h1>
<p align="center">
  <a href="README.md">English</a> &nbsp; / &nbsp; <strong>简体中文</strong>
  &nbsp; · &nbsp; <a href="#控制回路">控制回路</a>
  &nbsp; · &nbsp; <a href="#赛道实测">赛道实测</a>
  &nbsp; · &nbsp; <a href="#编译与运行">编译与运行</a>
</p>

这是曼彻斯特大学电子与电气工程系大二的**嵌入式系统课程项目（Embedded Systems Project）**。我们是 **Group 11（第 11 组）**。在 12 周里，我们设计了底盘、搭建了传感器电路，并编写了这套 C++ 固件。小车的任务是沿白线自主过弯、爬坡，在指定区域收到蓝牙指令后原地掉头 180°，再沿线返回并停车。

<p align="center">
  <img src="doc/media/buggy.jpg" width="63%" alt="Group 11 小车实物，车身上方是分层安装的控制板，前部下方是绿色传感器电路板">
  <img src="doc/media/home-track.jpg" width="33.3%" alt="小车在黑纸和白色胶带铺成的自制赛道上">
  <br>
  <sub>左图为装配完成的小车，右图为我们用黑纸和 24 mm 宽白胶带铺设的测试赛道。</sub>
</p>

## 控制回路

横向排列的五个传感器负责判断**白线在车身哪一侧**。第六个传感器装在更靠前的位置，让小车在入弯前有时间减速。主控板采用 STM32 Nucleo-F401RE，比赛模式下的目标控制周期为 **1 ms**，控制器根据实测时间间隔更新。

| 环节 | 小车如何响应 | 对应代码 |
| --- | --- | --- |
| 感知 | 对六路 TCRT5000 反射信号进行标定和滤波。S1–S5 的位置权重从 −1 到 +1，中央的 S3 权重为 0。 | [传感器采样](src/lsens.cpp) · [位置估计](src/line_follower.cpp) |
| 转向 | 外环 PID 根据横向偏差调整左右轮的目标速度差。前置传感器 S6 参与弯道减速和转向补偿。 | [比赛主循环](src/main.cpp) · [控制参数](include/tuning_config.hpp) |
| 驱动 | 左右轮各有一个 PI 速度环。控制器比较编码器实测轮速和目标轮速，分别调节两路 20 kHz PWM 输出。 | [电机驱动](src/motor.cpp) · [控制器](include/pid_controller.hpp) |
| 返程 | 收到小写 `t` 后，两轮反向转动。控制器根据编码器脉冲数判断掉头进度。小车重新稳定识别返程白线后，才会在确认白线消失时停车。 | [掉头控制](src/turn_180.cpp) · [蓝牙指令解析](src/ble_parser.cpp) |

<details>
<summary><strong>展开查看 Group 11 的控制系统框图</strong></summary>

![S1–S5 用于循迹转向，S6 辅助调速，编码器提供轮速反馈。蓝牙掉头指令可暂时接管电机控制。](doc/media/control.png)

框图展示了主要信号路径。最终版固件还在[比赛主循环](src/main.cpp)中使用 S6 辅助修正转向，白线位置的加权计算仍只使用 S1–S5。

</details>

## 赛道实测

<p align="center">
  <img src="doc/media/heats-track.jpg" width="100%" alt="正式赛道的木质坡道、下坡段和由细白线标出的连续 S 弯">
  <br>
  <sub>TD4 正式测试赛道上的坡道和连续 S 弯。</sub>
</p>

**两次正式测试中，小车都通过了坡道和弯道，抵达掉头区。** 但两次发送的第一条掉头指令都没能触发转向，因此没有取得正式完赛时间。在额外测试中，指令被成功识别后，小车完成了 180° 掉头。

下一轮测试，我们会优先验证两个问题。

- **线宽如何影响速度？** 自制赛道用了 24 mm 宽的白胶带，正式赛道的线宽规格为 17 ± 3 mm。基础速度设为 2.0 m/s，但比赛中大部分路段的观察速度约为 1.0 m/s。我们的推测是，白线变窄降低了检测置信度，导致控制器频繁减速。要验证这一点，需要同步记录置信度、S6 读数和速度缩放系数。
- **掉头指令在哪一步失效？** 当前解析器要求收到小写 `t` 和行结束符。后续可以分别记录“已收到指令”和“电机已开始掉头”两个事件，区分通信问题与执行问题。现有记录还不足以确定漏触发的具体原因。

## 编译与运行

项目采用 **Mbed CLI 1**、GNU Arm 工具链和 **NUCLEO_F401RE** 开发板。仓库包含 QEI 编码器驱动，其他外部依赖的版本由 `.lib` 文件指定。小组原开发环境使用 Python 3.11.9。

```bash
git clone https://github.com/Johnnycn123/ESP_Software.git
cd ESP_Software
mbed deploy
mbed compile -m NUCLEO_F401RE -t GCC_ARM
```

先对照[引脚定义](include/pins.hpp)核对接线。编译完成后，将 `BUILD/NUCLEO_F401RE/GCC_ARM/` 下生成的 `.bin` 文件复制到 Nucleo 的 USB 盘，再复位开发板。首次检查控制指令时，让驱动轮悬空。

### 蓝牙指令速查

固件会尝试将蓝牙设备命名为 `Group11`。蓝牙模块串口波特率为 **9,600**，USB 调试串口为 **115,200**。指令区分大小写，每条指令以回车（CR）或换行（LF）结束。

| 指令 | 功能 |
| --- | --- |
| `N` | 与按下摇杆按钮相同。每次切换一个状态，顺序为空闲 → 就绪 → 行驶 → 空闲。 |
| `GO` | 从就绪状态发车。 |
| `t` | 行驶中请求原地掉头 180°。 |
| `RV:0.4` | 把基础速度设为 0.4 m/s，用于低速测试。 |
| `LOG:1` / `LOG:0` | 切换完整和精简两种遥测输出。 |

**延伸阅读** · [原始安装说明与 VS Code 配置](doc/ORIGINAL_SETUP.md) · [调参指南](doc/TUNING_GUIDE.md) · [蓝牙指令实现](src/ble_parser.cpp)

早期指南还提到了其他测试模式。最终版只保留 `IDLE` 和 `RACE` 两个主状态，后者又分为就绪和行驶两个阶段。
