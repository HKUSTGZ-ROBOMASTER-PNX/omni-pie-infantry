# 云台位置激励实验

本目录只提供激励信号和云台实验流程。控制线程每周期调用，不创建线程、不分配内存，
不提供传输、离线分析或自动辨识。对数扫频参考
[旧仓库的 Evaluate 实现](https://github.com/Nocetia/auto_system_identification/blob/f15769d5a54b3b98b228ad6afdf6c5893fa02d3a/system_identification.cpp)。

## Pitch 构建和启动

`DEBUG_ID_PITCH` 默认关闭。CMake 选项启用同名编译宏。

```powershell
cmake --preset h723_pitch_id
cmake --build --preset h723_pitch_id --parallel 5
```

烧录该目录的固件，并让 DAP 加载同一目录的 `embedded_framework.elf`。
该 preset 同时启用 `DEBUG_ID_PITCH=ON`、`ENABLE_ACQUISITION=ON`，使用已有双通道环形缓冲。
保持 `DEBUG_SINGLE_AXIS=0`，两个宏同时启用会报编译错误。
保持现有单电机测试配置 `cfg::motor_test` 为 `none`。

解锁并让 Fold 到达 UP 后，向全局 `volatile bool pitch_id_run` 写入 `true`。
控制器先按编码器位置回中，误差不超过 0.02 rad、速度不超过 0.05 rad/s，
连续稳定 0.5 s 后开始实验。10 s 未能稳定则撤销实验并保持当前可达位置。
开始请求默认 false，不会在上电时自行施加激励。

实验期间替换 Pitch 位置参考及解析速度、加速度参考，始终经过原位置环、
速度环和重力补偿，再以纯力矩模式驱动电机。激励结束、写入 false 或触发提前限位时，
重新初始化原控制器并保持退出时的编码器位置。力矩限幅继续使用正常 Pitch 配置，
当前为 3 N·m，驱动最终范围为 ±10 N·m。
需要再次实验时先写 false，经过一个控制周期后再写 true。
结束后保留位置保持，遥控器 Pitch 参考不会接管这次实验的保持位置。
退出实验固件后恢复正常参考控制。

Fold 离开 UP 或原有失联、姿态无效、超时、失能条件触发时，撤销实验，
遵循原有 Fold 保持或失能流程。已开始的实验不会在故障恢复后因请求仍为 true 而自动重启。

## 参数

所有实验参数集中在 `config.hpp`，修改 `pitch_settings` 的字段默认值后重新编译。
选择 `signal.type = mode::chirp` 或 `mode::random_step`。
幅值单位为 rad，正向与正常 Pitch 的 IMU roll 参考正向一致。
修改频率、幅值后需观察位置、速度跟踪和力矩饱和，控制器不会自动降低扫频幅值来补偿饱和。

| 参数 | 默认值 | 含义 |
|---|---|---|
| signal.duration | 20 s | 激励持续时间，不包含回中 |
| signal.start_frequency / end_frequency | 1 / 5 Hz | Chirp 起止频率 |
| signal.amplitude | 0.02 rad | Chirp 位置峰值，约 1.15° |
| signal.fade_time | 1 s | Chirp 两端各自淡入淡出时间 |
| signal.min_amplitude / max_amplitude | 0.01 / 0.02 rad | Random Step 位置绝对幅值范围 |
| signal.min_hold / max_hold | 0.05 / 0.2 s | Random Step 保持时间范围 |
| signal.seed | 1 | 可复现伪随机序列的种子 |

Chirp 使用对数频率的解析积分保持相位连续，两端采用余弦包络。
起止频率相同会退化为定频正弦，也支持下降扫频。
返回位置以及完整解析速度、加速度，包含频率变化和淡入淡出包络的导数。
例如 `q = center + A(t) * sin(phase)`，
速度为 `A'(t) * sin(phase) + A(t) * phase' * cos(phase)`。
Random Step 独立抽取符号、幅值及保持时间，同一配置、种子和采样时序产生相同序列。
阶跃边缘落在控制周期上，保持时间存在一个周期以内的离散误差。
位置阶跃不注入速度或加速度前馈脉冲，由现有位置环产生速度目标。

## 机械坐标和提前限位

复用 `cfg::gimbal.pitch_motor_min/max` 的编码器软限位。
实验相对角度为 `encoder - (min + max) / 2`，机械行程中心对应 0 rad，
没有改变正常 IMU 控制坐标。目前中心约为 -0.1690283 rad 编码器读数。
回中和结束保持通过现有 `pitch_direction` 将编码器误差转换成 IMU 参考角，
继续使用原 Pitch 双环。
回中稳定后将机械中心映射到当时的 IMU roll 参考并锁存，扫频围绕该世界角中心展开。
开始前检查位置幅值、固定限位余量和回中误差预算能够同时容纳在半行程内。

激励段分别检查朝向两侧边界的编码器速度，提前距离为
`limit_margin + outward_speed * reaction_time + outward_speed² / (2 * braking_acceleration)`。
默认固定余量 0.08 rad，反应时间 0.02 s，假定可用制动减速度 2 rad/s²。
到达任一提前边界即终止本次实验，并在同周期切回位置保持。原有最终编码器限位仍生效。

上述制动参数是初始假设，尚无实车制动距离验证，不能保证任意惯量和速度下均能避免碰撞。
首次实车应使用小幅激励核对运动方向和停止距离，再按实测调整余量及制动减速度。
触限或控制器持续饱和的记录不属于正常的小信号扫频。

## DAP 采集

仅启用实验宏时生成以下两个全局 `volatile float` 符号。
Gimbal 线程是唯一写入者，地址在该 ELF 中稳定，重新链接后应重新解析符号。

| ELF 符号 | 单位 | 数据来源 |
|---|---|---|
| pitch_torque_cmd | N·m | 单电机测试选择和最终 Torque 限幅后，交给 Pitch 驱动的指令 |
| pitch_gyro | rad/s | 与现有 Pitch 控制器完全相同的变换后角速度反馈 |

`pitch_torque_cmd` 包含回中、实验和结束保持阶段，失能时记为 0，
是驱动编码前的指令而非实测电机力矩，CAN 的 12-bit Torque 编码仍有量化误差。
Fold 的 MIT 保持阶段记录其 Torque 前馈项，不包含电机内部的位置增益输出，
因此只分析 UP 双环位置激励时段。
采集的是最终 Torque 与实际角速度，可用于后续闭环辨识。
如果评估位置参考到响应的跟踪频响，还需另外记录位置参考。

Pitch 绕 IMU X 轴，现有控制器使用 ZYX 欧拉角的 roll 导数。

```cpp
yaw_rate = (sin(roll) * gyro.y + cos(roll) * gyro.z) / cos(pitch);
pitch_gyro = gyro.x + sin(pitch) * yaw_rate;
```

这里的 gyro 是当前姿态服务输出的 IMU 体坐标角速度，单位为 rad/s。
不要用原始 `gyro.y` 或按字段名字选取 `attitude.pitch` 代替。
Pitch 反馈无效时写入 NaN。控制周期为 1 ms。
同时启用 `ENABLE_ACQUISITION` 时，每周期在最终 Torque 指令确定后调用现有
`acquisition::record({pitch_torque_cmd, pitch_gyro})`。通道 0 为输入 Torque，
通道 1 为输出角速度，覆盖回中、激励和结束保持各阶段。实验构建不再记录温度和 gyro.z。
关闭实验宏时保留普通 acquisition 的温度和 gyro.z 记录。

使用现有 `dap_acq` 读取 `g_acq_ring`、`g_acq_write_count` 及其余既有元数据，
本模块不新增传输实现。也可直接按上述两个全局符号约 1 kHz 观测，
但 DAP 两次独立内存读取并非原子快照。

## 验证

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File app/tests/run_control_tests.ps1 -Suite identification
```

测试覆盖扫频公式、包络与扫频解析导数、定频和下降扫频、随机复现、幅值范围、回中稳定、超时、
提前限位、结束保持、变换后角速度及电机失联退出。仿真反馈验证不能替代实车机械验证。

## Yaw 位置随机阶跃

`excitation.hpp` 提供 `excitation::random_step(elapsed)`，先调用 `start(config)`，
再以单调递增的实验秒数取样。返回位置、速度、加速度三元组，阶跃的速度、
加速度前馈均为 0，由原位置环产生速度目标。`sample(elapsed)` 的 Random Step 模式也复用此函数。

```powershell
cmake --preset h723_yaw_id
cmake --build --preset h723_yaw_id --parallel 5
```

该 preset 启用 `DEBUG_YAW_ID=ON`、`ENABLE_ACQUISITION=ON`，关闭 Pitch 辨识宏。
F8 选择 `h723_yaw_id`，Studio 加载 `build/h723_yaw_id/embedded_framework.elf`。
两个轴的辨识宏不可同时启用，因为当前实验采集采用单轴双通道布局。
本模块不执行烧录或自动启动实验。

解锁并等待姿态服务有效后，把全局 `volatile bool yaw_id_run` 设为 true。
Yaw 先用原双环回到当前 `cfg::chassis.yaw_front` 车头编码器角，
误差不超过 0.02 rad、速度不超过 0.05 rad/s，连续稳定 0.5 s 后开始随机阶跃，
回中超过 10 s 则结束并保持当前位置。

参数集中在 `config.hpp` 的 `yaw_config`，与 Pitch 标定值分开。

| 参数 | 默认值 |
|---|---|
| signal.type | mode::random_step |
| signal.min_amplitude / max_amplitude | 0 / 40°，以 rad 存储 |
| signal.min_hold / max_hold | 0.5 / 1.5 s |
| signal.duration | 20 s，不包含回中 |
| signal.seed | 1 |

目标编码器角为 `yaw_front + signed_random_amplitude`。
当前车头值为 3.0705016 rad，对应目标范围约为 2.37237～3.76863 rad。
运行时始终读取仓库标定值，没有另外复制车头常量。
偏移正向为编码器增大方向，使用 `cfg::chassis.yaw_direction` 转换成 IMU 参考角，
再用最近的连续 yaw 分支进入原双环。电机力矩、角速度限制及使能、失联处理沿用正常控制。
该范围约束位置目标，实际超调仍取决于双环参数，没有将它当作额外机械硬限位。
实验期间保持底盘静止，以便解释编码器相对底盘位置与 IMU 世界角速度的关系。
Pitch 继续执行原控制流程，不会被 Yaw 激励覆盖。

结束或将 `yaw_id_run` 设为 false 后，锁存退出时的编码器位置并继续双环保持。
再次开始需先 false 一个周期，再 true。故障退出后请求保持 true 不会自动重启，
结束保持期间普通 Yaw 位置输入不会接管实验保持目标。

每个 Gimbal 周期调用现有 `acquisition::record({yaw_torque_cmd, yaw_gyro})`。

| 通道 | 全局 ELF 符号 | 数据 |
|---|---|---|
| 0，input | yaw_torque_cmd | 最终限幅后交给驱动的电机 Torque，N·m |
| 1，output | yaw_gyro | 与原控制器一致的变换后 yaw 角速度，rad/s |

这两个变量均为 `volatile float`，仅实验宏开启时存在，
使用原 `g_acq_ring`、`g_acq_write_count` 和既有元数据采集。
Yaw 速度仍为 `(sin(roll) * gyro.y + cos(roll) * gyro.z) / cos(pitch)`，
不是直接使用原始 `gyro.z`。Torque 保留电机坐标的正负号，
因此它与 IMU yaw 角速度的方向关系由现有标定决定。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File app/tests/run_control_tests.ps1 -Suite yaw_identification
```
