# RoboMaster 校内赛工程机器人

2026 年 12 月，我们「广告招租位」队在香港科技大学（广州）RoboMaster 校内赛中获得**亚军**。我负责 STM32 电控固件，实车在比赛中完成了 **175% 匀速档视觉兑换**和能量单元插杆。

## 比赛成绩

瑞士轮 4 战全胜，积 8 分排名第一。八强赛和半决赛均以 2–0 获胜，决赛以 0–3 负于 Goooo。

据 [PnX 校内赛赛程系统](https://competition.hkustgzpnx.com/)（2027 赛季）统计，我队单局最高 869 分，局均 661.8 分。

## 自动兑换

近距离跟随时，兑换框一旦反向就容易移出相机视野。我们把投放安排在框从左向右移动的这一程。

1. 操作手提前闭铲。入口 RFID 触发后，机器人抬臂、前进并左移等框。
2. 确认框向右移动后，底盘横移跟随并调整前后距离。连续对齐 300 ms 后开铲，开铲前丢框满 300 ms 则左移重试。
3. 投放后，机器人先后退一段距离，再对准出口标识，倒车退出。

## 电控实现

- **底盘** · 四个 M2006 驱动麦克纳姆轮，采用[轮速 PID](app/Src/motor_control.cpp) 和基于 BMI088 的[航向角、角速度串级控制](app/Src/remote_control.cpp)。
- **视觉** · 通过串口[接收 MaixCAM 数据](app/Src/vision.cpp)，移动框跟随和出口对齐使用[独立的横移 PID](app/Src/self_driving.cpp)。流程见[自动兑换状态机](app/Src/auto_exchange.cpp)。
- **机构** · [四路舵机](app/Src/exchange.cpp)控制大臂和分体铲。插杆时，操作手微开铲子卡住能量单元的大头，让小头靠重力垂下，再降臂压入。

## 构建

比赛用板为 STM32F407 C 板。需要 CMake 3.22+、Ninja、Arm GNU Toolchain 和四个[子模块](.gitmodules)的 GitHub SSH 访问权限。

```sh
git clone --recurse-submodules https://github.com/HspradsH/rm-campus.git
cd rm-campus
cmake --preset f407_cboard
cmake --build --preset f407_cboard
```

基于 [PNX STM32 模板](https://github.com/HKUSTGZ-ROBOMASTER-PNX/pnx_stm32_template) 开发，采用 [MIT 许可证](LICENSE)。
