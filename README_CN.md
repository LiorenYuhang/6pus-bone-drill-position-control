# 6-PUS 手持骨钻研究 · 位置伺服与主动姿态稳定

[English](README.md) · **简体中文**

手动倾斜基座时，怎样让 Stewart 平台的上盘保持原来的朝向？这个 ROS 2 工程用基座 IMU 测量扰动，用上盘 IMU 观测补偿后的姿态。控制器把目标位姿换算成六根电缸的位置指令，由驱动器执行位置伺服。

[看姿态稳定实机演示](https://lyhhub.pages.dev/start-here/active-stabilization/?case=attitude) · [从机构建模读起](https://lyhhub.pages.dev/start-here/active-stabilization/) · [对比三种驱动方式](https://lyhhub.pages.dev/2026/11/13/6-pus-stewart-5-position-to-native-force-control/) · [个人网站](https://lyhhub.pages.dev/)

## 从实验读到源码

| 想了解的问题 | 网站文章 | 仓库入口 |
| --- | --- | --- |
| 一个位姿怎样变成六轴指令？ | [第三篇 · ROS 2 实机运动与工作空间](https://lyhhub.pages.dev/2026/09/16/6-pus-stewart-3-ros2-real-hardware/) | [运动学](bone_ws/src/pus6_kinematics/) · [轨迹控制](bone_ws/src/pus6_control/) |
| 前馈之后，上盘还剩多少姿态误差？ | [第四篇 · 三种补偿方案与实机曲线](https://lyhhub.pages.dev/2026/10/12/6-pus-stewart-4-attitude-stabilization/#2-真机实验与控制性能分析) | [控制对比](docs/j11/J11_FINAL_CONTROL_COMPARISON.md) · [演示说明](docs/j14/J14_DEMO_ENTRYPOINTS.md) |
| 串口仍在收发，为什么会超时？ | [三进程日志与故障定位](https://lyhhub.pages.dev/2026/10/10/ros2-runtime-reliability-diagnostics/) | [驱动运行说明](docs/j14/J14_PRODUCTION_DRIVER.md) |

本仓库下发位置目标。需要根据受力变化修正位置时，参见[受力反馈辅助位置控制](https://github.com/LiorenYuhang/6pus-bone-drill-force-assisted-position-control/blob/main/README_CN.md)。要直接下发轴向力目标，参见[原生轴向力控](https://github.com/LiorenYuhang/6pus-bone-drill-force-control/blob/main/README_CN.md)。三个项目各自维护 ROS 2 工作空间。

## 控制方法

三种方案共用基座姿态前馈。差别在于怎样使用上盘 IMU 的测量结果。

| 方案 | 上盘 IMU 的作用 |
| --- | --- |
| SO(3) 前馈 | 记录上盘响应，用于评价补偿效果。 |
| 前馈 + P/PD | 用姿态残差做反馈。Roll 用 P，Pitch 和 Yaw 用 PD，积分增益均为零。 |
| 前馈 + 一阶 LADRC | 三个线性扩张状态观测器分别估计各轴的等效扰动，用于残差补偿。 |

第四篇沿用 PID 这一类控制器的名称，表中列出仓库保留的具体增益结构。三种方案均有样机运行记录。手动扰动在幅度和节奏上存在差异，不能据此得出统一的性能排名。

## 运行与测量

主进程处理 ROS 指令，UART 子进程独占电机串口，反馈桥负责发布状态。三者在伺服开始前确认就绪。驱动监测反馈间隔、数据时效和指令超时。兼容转发节点位于这三个进程之外。

- **记录时长**　静态伺服记录为 600 s。P/PD 和 LADRC 各有 60 s 会话，包含启动检查与参考姿态捕获。静态记录中出现过调度时间基准重置。
- **工作空间**　以 `OPERATING_HOME` 为参考逐轴测量的范围，不能直接组合成六轴同时可达的工作空间。
- **测量方法**　编码器数据通过正运动学重建位姿，上盘 IMU 观测姿态。绝对定位精度和重复性仍需独立测量。
- **控制边界**　强扰动下可能出现残差饱和和执行器跟踪滞后。观测器状态在记录期间有界，结论限于对应工况。

[查看 J8 九阶段运动数据](results/stewart3_j8_figure6_20260916_135013/) · [HOME 附近的跟踪记录](agent_docs/reports/REAL_HARDWARE_PERFORMANCE_SUMMARY.md) · [全部数据索引](results/README.md)

## 在没有样机的电脑上阅读与构建

建议使用 Ubuntu 24.04、ROS 2 Jazzy、colcon 和 pytest。[代码教程](docs/整体学习参考/6PUS_ROS2_CODE_LEARNING_TUTORIAL.md)按指令下发和状态反馈两条路径介绍各软件包。以下示例构建工作空间，再单独检查 J8 记录器。

```bash
git clone https://github.com/LiorenYuhang/6pus-bone-drill-position-control.git
cd 6pus-bone-drill-position-control/bone_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
python3 -m pytest scripts/test_j8_figure6_recorder.py -v
```

## 样机演示与停机

> **以下脚本会启动实机控制。** 先阅读[伺服操作说明](docs/整体学习参考/6PUS_SERVO_OPERATION_GUIDE.md)和[演示指南](docs/j14/J14_DEMO_ENTRYPOINTS.md)，确认样机、急停和操作授权。一次只运行一个控制入口。

| 模式 | 入口脚本 |
| --- | --- |
| **Base SO(3) Feedforward** | [run_j14_demo_feedforward.sh](./bone_ws/scripts/run_j14_demo_feedforward.sh) |
| **Feedforward + Classical P/PD** | [run_j14_demo_feedforward_pd.sh](./bone_ws/scripts/run_j14_demo_feedforward_pd.sh) |
| **Feedforward + First-order LADRC** | [run_j14_demo_feedforward_ladrc.sh](./bone_ws/scripts/run_j14_demo_feedforward_ladrc.sh) |

`OPERATING_HOME` 是六轴各 1000 步的运行参考，`STORAGE_PARK` 是收拢断电位置。正常退出先返回 HOME，再暂停六轴并释放资源。故障退出跳过 HOME，进入暂停与清理流程。运动写入不自动重试，故障后不自动恢复运行。

<details>
<summary>按实验阶段查阅版本与报告（J10–J14）</summary>

| 历史来源基线 | 来源 / 版本 |
| --- | --- |
| 运动表征 | [J10](./agent_docs/stages/J10/J10_FINAL_SUMMARY.md) — `v1.0-j10-axis-wise-workspace-qualified` |
| 纯前馈资格验证 | [J11-M1](./agent_docs/stages/J11/J11_M1_FINAL_SUMMARY.md) — `v1.0-j11-m1-feedforward-hardware-qualified` |
| 经典 P/PD 基线 | [J11](./agent_docs/stages/J11/J11_FINAL_SUMMARY.md) — `v1.0-j11-attitude-stabilization-frozen` |
| 经典控制动态/负载表征 | [J12](./agent_docs/stages/J12/J12_FINAL_SUMMARY.md) — `v1.0-j12-classical-dynamic-performance-frozen` |
| LADRC 工程资格验证 | [J13](./agent_docs/stages/J13/J13_FINAL_SUMMARY.md) — `v1.0-j13-ladrc-attitude-residual-control-qualified` |
| 运行可靠性基线（CLOSED / FROZEN） | [J14-A](./agent_docs/stages/J14/J14_FINAL_SUMMARY.md) — `v1.0-j14-a-three-process-runtime-reliability-qualified` |

[阶段文档索引](agent_docs/README.md)

</details>

## 许可说明

仓库未设置统一许可证。各 ROS 软件包的许可信息见相应的 `package.xml`。第三方代码保留原有声明，例如 [STM32 固件中的说明](STM32/sensor/IMU/Core/Src/system_stm32h7xx.c)。
