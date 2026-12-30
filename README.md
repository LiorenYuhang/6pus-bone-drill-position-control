# 6-PUS handheld bone drill · Position servo and attitude stabilization

**English** · [简体中文](README_CN.md)

When the handle tilts, can a Stewart platform keep its initial orientation? This ROS 2 workspace uses a base IMU to measure the disturbance and a platform IMU to observe the residual tilt. Inverse kinematics converts the desired pose into six actuator **position targets**.

[Watch the hardware demo](https://lyhhub.pages.dev/start-here/active-stabilization/?case=attitude) · [Explore the research series](https://lyhhub.pages.dev/start-here/active-stabilization/) · [Compare the three drive interfaces](https://lyhhub.pages.dev/2026/11/13/6-pus-stewart-5-position-to-native-force-control/) · [Website](https://lyhhub.pages.dev/)

## From the experiment to the code

| Question | Field notes in Chinese | Repository |
| --- | --- | --- |
| How does a pose become six commands? | [Part 3 · Motion and workspace](https://lyhhub.pages.dev/2026/09/16/6-pus-stewart-3-ros2-real-hardware/) | [Kinematics](bone_ws/src/pus6_kinematics/) · [Trajectory control](bone_ws/src/pus6_control/) |
| How much tilt remains after compensation? | [Part 4 · Controller comparison](https://lyhhub.pages.dev/2026/10/12/6-pus-stewart-4-attitude-stabilization/#2-真机实验与控制性能分析) | [Metrics](docs/j11/J11_FINAL_CONTROL_COMPARISON.md) · [Demo guide](docs/j14/J14_DEMO_ENTRYPOINTS.md) |
| Why did the controller time out while the UART was still active? | [Tracing a fault across three processes](https://lyhhub.pages.dev/2026/10/10/ros2-runtime-reliability-diagnostics/) | [Driver guide](docs/j14/J14_PRODUCTION_DRIVER.md) |

Two companion workspaces change the role of force. [Force-assisted position control](https://github.com/LiorenYuhang/6pus-bone-drill-force-assisted-position-control) adjusts each position target from measured load changes. [Native force control](https://github.com/LiorenYuhang/6pus-bone-drill-force-control) sends axial force targets to the drives.

## Attitude control

All three controllers compensate for base rotation on SO(3). They differ in how they use the moving platform's IMU.

| Method | Role of the platform IMU |
| --- | --- |
| Feedforward | Records the response for evaluation. |
| Feedforward + P/PD | Feeds back residual attitude error. Roll uses P, pitch and yaw use PD, and all integral gains are zero. |
| Feedforward + first-order LADRC | Three linear extended state observers estimate disturbances for residual correction on each axis. |

Part 4 uses the family name PID. The table gives the specific structure retained here. All three methods have run on the prototype. The amplitude and timing of manual disturbances varied across trials, which limits direct comparisons.

## Runtime and measurement

The parent handles ROS commands, the UART child owns the motor bus, and the feedback bridge publishes actuator state. The three processes coordinate startup and monitor command timeouts and feedback age. The compatibility relay runs separately.

- **Recorded duration.** A 600 s static session included scheduler re-anchoring events. Separate 60 s P/PD and LADRC sessions included preflight and reference capture.
- **Workspace.** Single-axis sweeps around `OPERATING_HOME` establish individual limits. Coupled six-axis reachability requires separate evaluation.
- **Measurement.** Forward kinematics reconstructs pose from encoders. The platform IMU observes attitude. External absolute accuracy and repeatability remain unmeasured by this procedure.
- **Limits.** Strong disturbances can saturate residual commands and produce actuator lag. Observer states stayed bounded in the recorded windows only.

[J8 nine-phase motion data](results/stewart3_j8_figure6_20260916_135013/) · [Near-HOME tracking](agent_docs/reports/REAL_HARDWARE_PERFORMANCE_SUMMARY.md) · [Dataset index](results/README.md)

## Build and inspect without a robot

The [code walkthrough](docs/整体学习参考/6PUS_ROS2_CODE_LEARNING_TUTORIAL.md) traces commands and feedback through the ROS packages. With Ubuntu 24.04, ROS 2 Jazzy, colcon and pytest installed, build the workspace and check the J8 recorder separately.

```bash
git clone https://github.com/LiorenYuhang/6pus-bone-drill-position-control.git
cd 6pus-bone-drill-position-control/bone_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
python3 -m pytest scripts/test_j8_figure6_recorder.py -v
```

## Hardware demos and shutdown

> **These scripts start active hardware control.** Read the [servo operation guide](docs/整体学习参考/6PUS_SERVO_OPERATION_GUIDE.md) and [demo guide](docs/j14/J14_DEMO_ENTRYPOINTS.md). Confirm the operating reference, emergency stop and operator authorization before using a single entry point.

| Mode | Entrypoint |
| --- | --- |
| **Base SO(3) Feedforward** | [run_j14_demo_feedforward.sh](./bone_ws/scripts/run_j14_demo_feedforward.sh) |
| **Feedforward + Classical P/PD** | [run_j14_demo_feedforward_pd.sh](./bone_ws/scripts/run_j14_demo_feedforward_pd.sh) |
| **Feedforward + First-order LADRC** | [run_j14_demo_feedforward_ladrc.sh](./bone_ws/scripts/run_j14_demo_feedforward_ladrc.sh) |

`OPERATING_HOME` is the operating reference at 1000 steps per axis. `STORAGE_PARK` is the folded power-off position. Normal shutdown returns to HOME, pauses all axes and releases resources. Fault shutdown skips HOME and attempts to pause the drives. Motion writes have no automatic retries, and faults require operator intervention before resuming.

<details>
<summary>Reports and version tags by experiment (J10–J14)</summary>

| Historical source baseline | Source / version |
| --- | --- |
| Motion characterization | [J10](./agent_docs/stages/J10/J10_FINAL_SUMMARY.md) — `v1.0-j10-axis-wise-workspace-qualified` |
| Feedforward qualification | [J11-M1](./agent_docs/stages/J11/J11_M1_FINAL_SUMMARY.md) — `v1.0-j11-m1-feedforward-hardware-qualified` |
| Classical P/PD baseline | [J11](./agent_docs/stages/J11/J11_FINAL_SUMMARY.md) — `v1.0-j11-attitude-stabilization-frozen` |
| Classical dynamic/load characterization | [J12](./agent_docs/stages/J12/J12_FINAL_SUMMARY.md) — `v1.0-j12-classical-dynamic-performance-frozen` |
| LADRC engineering qualification | [J13](./agent_docs/stages/J13/J13_FINAL_SUMMARY.md) — `v1.0-j13-ladrc-attitude-residual-control-qualified` |
| Runtime reliability baseline (CLOSED / FROZEN) | [J14-A](./agent_docs/stages/J14/J14_FINAL_SUMMARY.md) — `v1.0-j14-a-three-process-runtime-reliability-qualified` |

[Stage index](agent_docs/README.md)

</details>

## Licensing

This repository has no project-wide license. See the individual ROS package manifests and the notices in third-party files such as the [STM32 firmware](STM32/sensor/IMU/Core/Src/system_stm32h7xx.c).
