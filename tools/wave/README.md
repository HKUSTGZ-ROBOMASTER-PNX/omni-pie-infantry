# 正弦参考

`sine.hpp` 是无状态的 header-only 工具。`wave::sine(phase, frequency, amplitude)`
返回位置、解析速度和解析加速度。相位单位为 rad，频率为 Hz，幅值为 rad。
默认频率 1 Hz，幅值 0.07 rad。调用方负责推进相位及确定中心位置。

Pitch 调试在 `app/robot/configs/build_config.hpp` 将 `DEBUG_SINGLE_AXIS` 设为 1 后启用。
仅在 Fold UP 到位、Pitch 双环运行时覆盖参考，以进入 UP 时的 IMU Pitch 角度为中心。
全局变量 `pitch_sine_frequency`、`pitch_sine_amp` 可在线修改，默认 1 Hz、0.07 rad。
改变幅值会直接改变参考，频率修改后保留当前相位。将幅值设为 0 可保持中心位置。
现有编码器限位仍然生效，触及限位的周期不适合用于辨识。
此宏只覆盖 Pitch 参考，Yaw 仍遵循原有输入。

`DEBUG_TUNE=1` 时，全局变量 `pitch_gravity_gain` 可在线调整重力补偿。
当前模型为 `gain * cos(IMU roll)`，经过 Pitch 方向换算后叠加到电机力矩，
最终受已有力矩限幅和编码器边界约束。gain 单位为 N·m，默认 0。
该模型未包含连杆传动比随角度变化的影响，需通过实测确认适用范围和增益符号。
确认参数后写回 `cfg::pitch_axis.ff.gravity_gain`，在线调参值重启后丢失。
