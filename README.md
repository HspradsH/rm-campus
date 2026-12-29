# Embedded Framework

基于 CMake 和 ARM GNU Toolchain 的嵌入式工程，支持 `h723_mc02` 和 `f407_cboard`。

## 目录与职责

| 目录 | 职责 |
| --- | --- |
| `boards` | CubeMX 工程、板级资源映射和启动入口；手写接入代码放在 wrapper 中 |
| `bsp` | GPIO、SPI、CAN、UART、PWM 等外设操作 |
| `libs` | 数学、控制、消息、CRC 等基础设施 |
| `devices` | 由应用驱动的 LED、电机、遥控器和裁判 UI，不创建后台线程 |
| `modules/imu` | BMI088、BMI270 和 DMIMU 采集服务、姿态输出、ESKF 和 BMI088 温控 |
| `modules/rfid` | 显式初始化的 RFID data 读取、蜂鸣提示和遥控输入限制 |
| `modules/referee` | 裁判接收线程、协议解析、类型缓存和可选类型回调 |
| `configs` | 用户 JSON 配置及生成脚本、生成头文件 |

根工程链接 `modules`，通过它引入设备、BSP 和基础库。各服务由应用显式启动；
RFID 仅在调用 `rfid::init()` 后创建读取线程。不启动 RFID 时，遥控默认允许。
RFID 的遥控限制在设备解码层执行，应用之前缓存的控制目标仍需由应用处理。

## 配置与接入

板载 BMI088、LED 和固定 GPIO 接线随选板切换；外置 IMU 总线和应用串口选择集中在
[`configs/user_config.json`](configs/user_config.json)，生成结果为 `configs/include/user_config.hpp`。UI 当前以 USART1 为示例，
请按实际接线修改。配置头不初始化设备，调用方式见 [devices 文档](devices/README.md#应用资源选择)。

配置入口为 `configs/scripts/generate_config.cmake`，输入保持一个 JSON，输出保持一个头文件。
入口组织公共校验、通信参数、IMU 参数和板级资源选择，C++ 输出布局由独立模板描述：

| `configs/scripts/` 文件 | 职责 |
| --- | --- |
| `values.cmake` | 数值、布尔值和三维向量校验 |
| `communication.cmake` | UI、PS2、遥控与裁判接收参数 |
| `imu.cmake` | IMU 协议、AHRS、ESKF 和温控参数 |
| `boards.cmake` | 板级资源、启用选择和资源冲突检查 |
| `user_config.hpp.in` | 生成头文件模板 |

添加配置项时，在对应参数文件中读取并校验，在模板中声明 C++ 字段。
CMake 配置阶段自动生成头文件，构建时会检测 JSON 修改并重新生成。只更新编辑器配置头、
不编译固件时运行 `cmake -P configs/scripts/generate_config.cmake`。
生成头文件随仓库提交，初次打开无需构建；不要直接编辑它。
资源名称引用各板 `config.hpp` 已有定义，`none` 表示未连接。串口协议格式由生成脚本固定，
不属于接线选择。

| JSON 字段 | 用途 |
| --- | --- |
| `boards.<板型>` | 串口/CAN/PS2 资源、遥控器启用选择和板级温控参数 |
| `ahrs` | 采样周期、线程栈、恢复策略、传感器零偏及 ESKF 参数 |
| `dmimu` | 设备 ID、主动/请求模式、组帧及离线超时 |
| `bmi270` | 命令 ID、反馈帧选择、启动校准和偏置 |
| `bmi088_heater` | 温控周期、温度超时、稳定判定、线程优先级和栈大小 |
| `referee` | 接收线程优先级、周期、离线超时和 `stack_size`（默认 2048 字节） |
| `ui`、`ps2` | 发送超时、PS2 时序及死区 |
| `remoter` | 供应用组织遥控处理的调度参数，不会创建遥控线程 |
| `application.imu_offset` | 应用参考点到 IMU 的位移，设备服务不自动执行位置补偿 |

`ahrs` 保存 IMU 调度参数。应用通过 `imu::start_bmi088(output)`、`imu::start_bmi270(output)`
或 `imu::start_dmimu(output, mutex)` 启动所需服务，为每个 IMU 提供独立的
`imu::attitude::output` 对象。订阅方式和 CAN 启动顺序见 [模块接入文档](modules/README.md)。

裁判系统通过 `referee::init(user_config::referee)` 启动。接收线程完成组帧、校验和解析，
应用用 `referee::read(sample<T>&)` 读取已解析的数据；需要逐包处理时，在 `referee::callbacks`
中注册对应类型，回调直接接收 `sample<T>`，无需再次解包。缓存读取和回调示例见
[模块接入文档](modules/README.md#裁判接收)。

遥控输入选择、控制映射和失联策略由应用决定，使用方式见 [设备文档](devices/README.md)。
共享总线须按各接口约定协调所有权和互斥；裁判回调运行在接收线程中，不能阻塞。

## F407 升降与铲子

启动时调用 `exchange::init()` 装载 TIM1 四路初值。遥控线程每轮调用
`exchange::update(ms, cmd)`，时间取 HAL 毫秒计数。CH1/2 控制升降，CH3/4 控制铲子。
两组的初始位置、手动和自动端点均在 `app/Src/exchange.cpp` 中按 `{左脉宽, 右脉宽}`（µs）标定。
手动和自动速度（µs/s）分别设置。行程较长的一侧按设定速度运动，另一侧按比例跟随。

按住 L1/L2 抬升或下降，R1/R2 打开或关闭，松开保持。按住 □ 再点对应肩键，
从当前指令位置自动走到预设位置。两组可同时动作，完成状态以目标脉宽为准。

手动和独立跟随时，松开肩键并点按 SELECT，两组舵机同时以各自的自动速度到达隧道位置。
按 ○ 可中止，到位后可用肩键微调。完整兑换期间或任一组正在自动运动时忽略本次按键。
在 `app/Src/exchange.cpp` 分别调整两行“隧道位置”，初值为大臂手动最低、铲子全闭。
实车标定前先确认铲子离地间隙和整车高度。

| 按键 | 调试功能 |
|---|---|
| △ | 切换视觉跟随，肩键仍可控制舵机 |
| □ + △ | 切换完整自动兑换，启动后直接抬臂 |
| ○ | 取消两组舵机动作并恢复手动，保持当前指令位置 |
| × | 按住时底盘停车，舵机和流程计时继续 |

在按下 △ 的瞬间判断 □，两个键可任意顺序松开。再次按同一组合返回手动。
遥控允许时，无有效手柄帧立即停止底盘，持续 200 ms 后取消调试和舵机动作。
触发入口 RFID 或按 □ + △ 前，先按住 R2 或用 □ + R2 关铲，确认闭合后再启动兑换。
进入自动模式会中止尚未完成的舵机动作，随后直接抬臂，不会自动补关铲子。
检测到 RFID 将遥控权限从允许切换为禁用时，机器人自动启动完整兑换流程。
若已处于自动兑换模式，则继续当前流程。禁用期间屏蔽遥控输入，不会重复启动兑换。
遥控权限恢复时，机器人退出自动兑换，取消两组舵机的自动动作并保持当前指令位置。
需要降臂时，操作手按住 L2 手动下降，或按住 □ 再点 L2 降至预设位置。

完整兑换在前进后定时左移。每次停车等框先等 120 ms，再用有效视觉帧判断方向。
连续两次帧间横坐标各增加至少 3 mm 才开始跟随，帧间隔超过 80 ms 或丢框后重新判断。
开铲前丢框满 300 ms 时定时向左返回，再次停车等框。左移途中不跟随，
开铲后不再重试。等待落料结束后保持开铲，切换出口识别并后退。
重试共用从启动算起的 60 s 总时限。
首次左移和返回的速度、时长在 `app/Src/auto_exchange.cpp` 顶部分别设置。

## 开发环境

安装以下工具，并将其可执行文件所在目录加入本机 `PATH`：

- CMake 3.22 或更新版本。
- Ninja。
- ARM GNU Toolchain（`arm-none-eabi-gcc`、`arm-none-eabi-g++`）。

仓库不保存个人工具链的绝对路径。更改 `PATH` 后，重新启动编辑器使其生效。
不要复制其他电脑上的 `build/`；CMake 缓存包含本机路径，应在本机重新配置。
需要个人配置时使用已被 Git 忽略的 `CMakeUserPresets.json`。

## VS Code

1. 打开仓库根目录，安装工作区推荐的 **CMake Tools** 和 **C/C++** 扩展。
2. 执行 `C/C++: Select a Configuration`，选择 `h723_mc02` 或 `f407_cboard`。
3. 直接编辑源码，使用补全、跳转和诊断；不需要 Configure 或 Build，也不需要 `build/` 目录。

IntelliSense 使用仓库内 `.vscode/c_cpp_properties.json` 的独立配置，从 `PATH` 查找
`arm-none-eabi-g++`，查询系统头文件与内置宏。所有工程路径都相对于工作区，
不依赖本机绝对路径、CMake 配置提供者或编译数据库。
两块板卡的 wrapper、HAL、CMSIS 和 ThreadX 端口分别配置，避免同名头文件混用。
`libs/`、`bsp/`、`devices/`、`modules/` 下新增头文件可直接参与解析，无需先加入构建。
共享代码一次按所选板卡的 Debug 配置分析。修改板卡宏或第三方包含目录时，
需要同步更新此文件；编辑器可见不代表该文件已接入实际构建。

需要构建固件时，再通过 `CMake: Select Configure Preset` 选择同名板卡并执行构建。
CMake preset 与 IntelliSense 配置独立选择，切板时需保持两者一致。
工作区已关闭打开工程时自动运行 CMake Configure。

本仓库默认使用微软 C/C++ 扩展提供语言服务和基于 `.clang-format` 的格式化。
如果本机安装了 clangd，请在此工作区禁用 clangd 扩展，避免两套语言服务同时运行。

如果已有窗口仍沿用旧配置，重新选择上述 C/C++ 配置并执行 `Developer: Reload Window`。
若仍有异常红线，执行 `C/C++: Log Diagnostics`，检查实际采用的 ARM 编译器、宏和包含目录。
真正的语法错误仍会正常显示；不要通过关闭诊断隐藏错误。

## 命令行构建

在仓库根目录运行：

```sh
cmake --preset h723_mc02
cmake --build --preset h723_mc02
```

构建 F407 时将上述两个命令中的 preset 名称改为 `f407_cboard`。
构建产物位于 `build/<preset名称>/`，编译数据库由 CMake 自动生成，供其他工具按需使用。

RFID 显式初始化及底层遥控限制见 [RFID 服务](modules/README.md#rfid)。
