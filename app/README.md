# Robot Application Architecture

> 机器人应用层架构设计与开发规范；控制数据不绑定上下板或单板部署。

## 当前实现与数据依赖

`robot/control/control.hpp` 集中定义业务数据和接口；`control.cpp` 只组织两条控制链。
Remote、Gimbal、Shooter、Chassis 业务函数及四个任务入口已实现，Vision 已接入 USB 收发。
TaskInput 聚合遥控、姿态、视觉目标和裁判数据，处理换头并生成视觉遥测。
VT03 由 Input 接入 UART DMA。云台和底盘任务各自读取本地电机反馈、执行控制并发送 CAN 命令。
下面第 1～31 节保留为架构设计参考，其中示例文件、API、CAN 编号不代表当前接线。

```text
VT03 receiver / gimbal_feedback ────────────────────┐
imu::attitude::output / vision::targets ─────────────┼→ TaskInput
referee::read() ────────────────────────────────────┘     ├→ gimbal_inputs → TaskGimbal
                                                        ├→ chassis_inputs → TaskChassis
                                                        └→ vision::telemetry → USB TX
```

- `gimbal_control::update(input)` 返回 `gimbal_output`，包含云台、发射命令和瞄准状态。
  TaskGimbal 持有 Yaw、Pitch 和 `gimbal::controller`，三者的生命周期覆盖 `gimbal_control`。
  Shooter 使用本周期的 `gimbal::status`，不会读取另一个线程或上一周期的瞄准结果。
- `chassis_control::update(chassis_input)` 独立返回 `chassis::output`，不依赖云台输出。
  使用 Yaw 电机机械角度实现 P 跟随、解耦和视角平移转换，再调用正方形 X 型全向轮逆运动学。
  轮速统一比例限速及安装方向转换已实现；轮速闭环和功率限制尚未接入。
- `remote::controller` 仅由 Input 任务持有，两个控制任务各自持有控制器实例和命令副本，
  不共享 PID 状态、电机对象，也不重复处理按键边沿。
- `gimbal::controller` 通过两个非拥有的 `axis_control&` 调用 Yaw/Pitch 控制器；
  被引用对象必须活得更久。当前 `pid_axis` 单独实现串级 PID、预测和前馈，替换控制律不需要改 Gimbal。
  `axis_ref` 包含位置边界，替换控制律也须遵守；预测后的 Pitch 目标和向外前馈不能越过边界。
  每轴的 `update` 和 `reset` 都接收 `axis_feedback`，引用仅在调用期间有效。
  `attitude` 是与目标同坐标系的世界角和欧拉角速度，`motor` 是该轴驱动上报的位置和速度，
  单位均为 rad 和 rad/s。两路取自本次输入快照，采样时刻可能不同。PID 使用 `attitude` 闭环。
  故障复位时电机反馈可能已过期，控制器应在恢复有效更新后再使用它生成目标。
- 所有电机结果均为 `motor_command`，包含模式和命令值，默认 `relax`，不包含上下板协议。
  Yaw 和展开到位后的 Pitch 使用 `pid_axis` 输出力矩。Pitch 外环跟踪 IMU X 轴的
  `roll`，内环跟踪 `roll_dot = gyro.x + sin(pitch) * yaw_dot`。正向推杆值
  `right_y > 0` 增大目标 roll。手动 Pitch 将摇杆角速度积分到角度目标，速度环给定来自
  位置环。视觉跟踪仍使用目标速度和加速度前馈。电机正转使 roll 减小，故 `pitch_direction = -1`。

### Fold 与 Pitch 联动

`fold_requested = true` 请求 DOWN。解锁默认请求 UP，按一次 fn1 请求 DOWN，再按一次请求 UP。
若解锁时机构处在收起位置，会自动展开。切换期间 Yaw 继续使用原有 IMU 闭环。
Fold 和 Pitch 的 MIT 位置使用编码器坐标，位置单位为 rad，速度单位为 rad/s。

- Fold 和 Pitch 同时起步，收起前不等待 Pitch 归零。中途反向时 Fold 从实测位置重新起步。
  展开和收起共用 `pitch_during_fold()`。它用 Fold 编码器实测角和 `cfg::fold.linkage`
  解四杆机构，再按输出杆转角映射到 Pitch 的两个标定端点 `pitch_zero = 0` 和
  `pitch_down = 0.97304`。杆长为轴心距（mm），输入杆初角相对机架杆在 DOWN 时测量（rad）。
  Fold 半程（-0.9885 rad）对应 Pitch 约 0.39982 rad。靠近 UP 时模型有小幅反向，
  Pitch 最低约 -0.00788 rad。`pitch_speed` 限制 MIT 指令的变化速度，实际跟随可能滞后。
- 到位要求位置误差不超过 `tolerance` 且速度绝对值不超过 `speed_tolerance`。到位后按较宽的
  `release_tolerance` 判断是否离开端点。UP 到位后，Pitch 从当前 IMU 角度接管双环 PID。
  DOWN 到位后，Pitch 继续按斜坡跟踪并保持 `pitch_down`。
- UP 机械软限位使用 `pitch_motor_min/max`。每周期将两端剩余行程按
  `roll + pitch_direction * (编码器端点 - 当前编码器位置)` 换算到姿态目标坐标。
  该换算假设直连、传动比 1:1。摇杆、鼠标、视觉和预测前馈共用这对边界。
  到达边界后屏蔽向外的力矩，仍允许反向退出。触限时保留 PID 状态。
- Fold 离线时自身 `relax`，Pitch 在丢失 Fold 反馈时锁存当前编码器位置。未确认 UP 或请求
  DOWN 时忽略摇杆、鼠标和视觉 Pitch 目标，禁止启动新一发自动拨弹。
  失能、IMU 无效或控制超时仍按原逻辑停止输出。

### Pitch 和 Fold 上板调试

1. 支撑机构，失能检查达妙上位机和 `robot_config.hpp` 中的 `dm_position_limit`、
   `dm_velocity_limit`、`dm_torque_limit`。Pitch 和 Fold 的 P_MAX 为 2π，Yaw 单独使用
   `yaw_position_limit`，根据转一圈的实测值暂按 4π 换算，需复核上位机设置。三轴共用
   V_MAX = 15，T_MAX = 10。量程或电机零位不同需重新读数。确认 Pitch 编码器增大时 roll 减小，
   Fold 和 Pitch 全行程都在同一圈内。按实车复核 Fold 两端、Pitch 展开限位和收起净空。
   当前 Fold UP/DOWN 参考值为 -1.977/0，Pitch 展开软限位从两端各内收 0.03。
   需在实车验证整个运动轨迹的机械净空。DOWN 不按坡度调整保持值。
2. `DEBUG_TUNE=1` 时，Gimbal 线程在每个周期末读取调参变量，下周期生效。
   Fold 的调参变量位于 `robot::debug` 下，Yaw 和 Pitch 使用全局调参变量。
   `debug_fold.mit` 和 `debug_fold.pitch_hold` 分别调 Fold 和 Pitch 保持的 MIT 增益。
   初值分别为 (20, 1.0)、(100, 1.5)。主线按 0～5 编码 Kd，实车需复核阻尼。
   `debug_fold.speed` 和 `debug_fold.pitch_speed` 的初值分别为 5 和 7 rad/s，填 0 暂停对应
   目标的推进。Kp 清零仍保留 Kd，失能使用 pause。首次解锁前支撑机构，先调低斜坡速度，
   检查两端和中途反向。
3. 全局变量 `pitch_pos_tuning`、`pitch_spd_tuning` 分别调整位置环和速度环，
   两者均提供 `kp`、`ki`、`kd` 和 `max_iout`。全局变量 `pitch_gravity_gain`
   调整重力前馈，当前使用 IMU roll 反馈角度计算余弦。
   Pitch 展开后的位置环初值为 (18, 0, 0.6)，速度环为 (1, 1, 0)，速度环积分限幅 2 N·m。
   满杆及速度环给定上限均为 4 rad/s，输出力矩上限为 3 N·m。上板先观察 UP 接管瞬间，
   再用小幅摇杆输入检查跟踪和回稳。将 Pitch 位置环全部置零后，手动摇杆无法驱动速度环。
   调试值重启后丢失，将确认的参数写回 `cfg::pitch_axis` 和 `cfg::fold.tuning`。
4. `DEBUG_TUNE=1` 时，全局 `yaw_ff_tuning` 提供 Yaw 前馈的七个字段，已加入现有第二组监视。
   `lead_time_s` 为预测时间（s）；`inertia` 为惯量系数（N·m/(rad/s²)），
   `damping` 为阻尼系数（N·m/(rad/s)），`gravity_gain` 为重力补偿幅值（N·m），
   `coulomb_friction` 为库仑摩擦力矩（N·m），`friction_smoothing_speed` 为过零线性段的速度阈值
   （rad/s）；`cmd_per_torque` 将所有前馈力矩换算为输出命令，当前力矩模式下为无量纲比例。
   Gimbal 线程在周期末读取七个字段并调用 `set_ff_params()`，下一周期生效；
   在线修改只保存在 RAM 中，重启后恢复 `cfg::yaw_axis.ff` 的配置值。

### Pitch 位置激励

通过 CMake 选项 `DEBUG_ID_PITCH=ON` 编译，参数和使用说明见
[`tools/identification`](../tools/identification/README.md)。
该模块通过位置参考激励 Pitch，保留双环和重力补偿，使用现有 DAP 工具采集 `pitch_torque_cmd`、
`pitch_gyro`，不添加通信或自动辨识。`h723_pitch_id` preset 同时启用 acquisition，
通过现有 `record` 接口按 Torque input、角速度 output 的顺序记录双通道。

### Yaw 位置阶跃激励

`h723_yaw_id` preset 启用 `DEBUG_YAW_ID` 和双通道 acquisition。
向全局 `yaw_id_run` 写 true 后，先回到 `cfg::chassis.yaw_front`，
稳定后在车头编码器角两侧各 40° 范围内生成随机位置阶跃。
原 Yaw 双环继续控制力矩，结束或撤销后保持退出时的编码器位置。
参数在 `tools/identification/config.hpp` 的 `yaw_config`，
采集通道依次为 `yaw_torque_cmd` 和 `yaw_gyro`。
F8 固件列表已包含 `h723_yaw_id`，详细说明见
[`tools/identification`](../tools/identification/README.md#yaw-位置随机阶跃)。

拨弹速度 PID 输出、最终电流指令和电流反馈的调试变量为
`robot::debug::trigger_pid_output/trigger_current_cmd/trigger_current_fdb`。
三个量均使用 DJI 原始电流单位，需启用 `DEBUG_TUNE`；最终指令是驱动限幅后用于 CAN 编码的值，
不表示总线已成功发送。PID 输出本身也经过 PID 输出限幅，可能与最终指令重合。

### PNX Studio 高速采集

用 `cmake --preset h723_acquisition` 和 `cmake --build --preset h723_acquisition` 构建采集固件。
`TaskGimbal` 在进入循环前初始化一次，随后按 BMI088 有效姿态样本的更新序号记录角速度。
三通道依次为 `gyro_raw_x`、`gyro_raw_y`、`gyro_raw_z`，单位 rad/s，使用传感器轴向。
数据在 BMI088 驱动单次 SPI 读取时完成量程换算，先保留未扣静态 `gyro_offset` 的值，
再交给 ESKF 所用的校准路径；采集读取的是保留下来的原始值。原 accel 三通道记录已注释。
Gimbal 线程读取的是最新快照，若 IMU 采样快于任务读取，仍可能跳过中间样本；
时间戳是调用 `acquisition::record` 时的 DWT 时间，不是传感器读数时刻。
Pitch/Yaw 辨识 preset 继续使用各自的双通道采集。

Studio 选择与板上程序匹配的 `build/h723_acquisition/embedded_framework.elf`，打开「高速采集」，
选择 `Compact float channels + DWT timestamp`，按名义 1000 Hz、Batch Size 1024 和 Poll Period
10 ms 测试。实际记录速率以 DWT 时间戳为准。采集可在执行器失能时完成。

### 遥控映射

新键鼠映射由 `configs/build_config.hpp` 中的 `KEYBOARD_CONTROL` 控制，默认为 `0`。
关闭时键盘、鼠标位移和鼠标按键不进入命令，仅保留遥控映射：

| 输入 | 行为 |
|---|---|
| pause 按下沿 | 解锁/失能；重置摩擦轮、自瞄、Fold 请求 |
| fn1 按下沿 | 切换 Fold 的 UP / DOWN 请求 |
| fn2 短按释放 | 按「关闭 → 预热 → 自动 → 关闭」循环切换发射状态 |
| fn2 长按 800 ms | 关闭发射；释放时不再执行短按切换 |
| trigger（`reading.button`）按下沿 | 切换手动云台/视觉跟踪，不切换发射状态 |
| 右摇杆 | 手动 Yaw/Pitch 角速度 |
| 左摇杆 | 按云台视角平移 |
| 左拨杆 | 中位 Follow，下位 Decoupled，上位小陀螺（自动 Decoupled）；均保留平移 |

将 `KEYBOARD_CONTROL` 设为 `1` 后，键鼠按下表映：

| 输入 | 行为 |
|---|---|
| W/S、A/D | 按云台视角前后、左右平移，与左摇杆叠加后限幅 |
| 鼠标移动 | 产生新帧 Yaw/Pitch 位移 |
| Q 按下沿 | 切换小陀螺；自动进入 Decoupled，旋转角速度为 `cfg::remote.wz` |
| SHIFT 按住 | Decoupled；未开启小陀螺时底盘角速度为零，释放后恢复 Follow |
| R 按下沿 | 退出小陀螺；换头期间底盘停转、停止平移，云台固定转 180°，到位后切换 Front/Rear |
| F 按下沿 | 切换 `aim_rune`，打符模式的下游处理待接入 |
| C 按下沿 | 切换 Fold 请求，与 fn1 相同 |
| X 按下沿 | 切换 `high_frequency`，解锁后初始为高弹频；速度选择待接入 |
| 右键按住 | 视觉跟踪；释放后按 trigger 锁存的状态选择手动或跟踪 |
| CTRL + Z | 进入 `relax`（锁存失能），需重新解锁 |

两种构建均由 fn2 控制发射状态。预热只转摩擦轮，拨轮每次释放沿请求一发；自动状态有新鲜视觉数据时要求
`mode == 2` 才拨弹，没有视觉数据时按拨弹速度连续输出。左键和 CTRL 不产生手动开火请求。

键鼠默认底盘模式为 Follow；Q 开启时 SHIFT 的释放不会退出小陀螺，Q 关闭后按 SHIFT 状态选模式。
底盘采用 x 向前、y 向左、wz 逆时针的坐标定义，因此 A/左移为正 y；
旧下板报文中向右为正的数值符号不直接沿用。旧腿长、跳跃等异构底盘命令没有套到全向轮底盘上。
旋转速度、键盘加速度及全部比例参数集中在 `cfg::remote`。

### 底盘跟随与解耦

`remote::command.chassis` 使用 `chassis::request`：`vx/vy` 是云台视角系速度，
`mode` 为 `follow/decoupled`，`head` 选择 `front/rear`，`wz` 仅在 Decoupled 使用。
`chassis::command` 只表示转换后的物理底盘系速度，底层轮速解算不处理模式。
Front/Rear 仅选择跟随对齐零位，物理底盘坐标系和轮序不变。TaskInput 启动时使用 Front，
R 换头完成后保持新的 Head，失能不清除已经完成的 Head。

四轮统一按俯视逆时针顺序排列：左前 LF、左后 LB、右后 RB、右前 RF。
`chassis_params::wheel_dir[0..3]`、轮速解算、反馈和输出结构均采用此顺序；
当前 FDCAN3 的反馈 ID 依次为 `0x201/0x202/0x203/0x204`。换头不重排物理轮子。

Yaw 以 2π 量程读到的两组车头和车尾位置按 4π 量程换算，绕回同一圈后分别取均值。
`cfg::chassis` 中 `yaw_front` 为 -2.2999033 rad，`yaw_rear` 为 0.8516122 rad。
云台左转时编码器减小、IMU 连续角增大，`yaw_direction` 为 -1。
跟随增益为 6 (rad/s)/rad，速度前馈系数为 0.9，角速度限幅为 3 rad/s，平移各轴限速 1.5 m/s。

初调先将左拨杆置下位解耦。Yaw 位置环初值为零，速度环 Kp 为 0.5，力矩限幅 0.5 N·m。
`DEBUG_TUNE=1` 时，Gimbal 线程每周期更新 `robot::debug` 下的只读观测量。
曲线 4 显示 `yaw_pos_ref`、`yaw_pos_fdb`、`yaw_imu`（连续角，rad），
以及 `yaw_vel_ref`、`yaw_vel_fdb`（rad/s）。
曲线 3 显示 `yaw_vel_ref`、`yaw_vel_fdb`（rad/s）及遥控器指令。
曲线 7 上图显示 `pitch_vel_ref`、`pitch_vel_fdb`（rad/s），
下图显示 `pitch_pos_ref`、`pitch_pos_fdb`（rad），均读取 Pitch PID 内部信号。
通过全局变量 `yaw_pos_tuning` 和 `yaw_spd_tuning` 分别调整位置环和速度环。
两者均可修改 `kp`、`ki`、`kd` 和 `max_iout`。积分限幅默认为 0，启用积分时需设置正限幅。
恢复位置环前先失能，以清除累积的角度目标。
确认能保持世界系方向后，再切中位测试跟随。

平移使用 `theta = wrap(yaw_direction * (yaw_position - yaw_front))` 转到底盘系，
因此 Front、Rear 和小陀螺下 W 都沿云台视线方向。Follow 的角速度为
`clamp(follow_velocity_gain * yaw_velocity + follow_kp * wrap(yaw_direction * (yaw_position - selected_zero)), ±follow_max_wz)`；
`yaw_velocity` 使用云台 IMU 的世界 Yaw 欧拉角速度，IMU 未就绪、过期或无效时退回 P 跟随。
Decoupled 直接使用请求的 `wz`，不叠加跟随输出。Follow 使用速度前馈加 P，没有积分或切模式历史。

云台 Yaw 仍由现有 IMU 世界角位置/速度闭环保持目标：无手动输入时底盘带动云台转动会产生
反向修正输出，切换底盘模式不重置云台目标。这里要求 IMU 表示云台姿态、坐标方向正确；
本版不额外叠加底盘旋转补偿。保持效果及 Front/Rear 零位仍需实机验证。

R 的 `ifturn` 边沿由 TaskInput 在调用遥控映射后立即消费，不交给下游任务处理单周期脉冲。
TaskInput 独占换头状态，并向两个任务发布同一份命令；云台使用 `gimbal::mode::turn` 和
持续的世界角 `yaw_target`，重复读取不会再加一次 π，也不需要新增跨任务事件队列。

前到后转 +π，后到前转 -π。目标在换头开始时锁定为「当前连续世界 Yaw ±π」，
之后不随底盘转动或电机反馈改变，也不对目标或到位误差取模。这样保留原来的观察偏角，
例如从 20° 转到 200°，而不是对准 Rear 的 180° 标定位置；Front/Rear 零位仍用于底盘跟随。
换头期间底盘强制 Decoupled、`vx/vy/wz=0`，屏蔽手动/自瞄 Yaw 和拨弹，保留 UP 时的手动 Pitch
及摩擦轮转速；鼠标累计量正常消费，结束后不补执行换头期间的操作。

连续世界角误差不超过 `cfg::chassis.turn_tolerance`（默认 0.03 rad），且世界 Yaw 角速度不超过
`turn_rate_tolerance`（默认 0.2 rad/s）时提交新的 Head，随后按当前 SHIFT/Q 选择恢复模式：
通常由新 Head 进入 Follow，SHIFT 按住时继续 Decoupled，不增加持续解耦状态。
Follow 会对齐剩余的车头偏角，不再追加云台掉头命令；恢复自瞄后，视觉目标仍可改变云台朝向。
R 会清除进入换头前的小陀螺状态；换头期间的新 R 不排队。失能取消未完成的换头；
所需反馈暂时无效时停止输出，保持待完成目标，反馈恢复后继续。未额外增加换头超时状态机。

自动状态启动一发必须同时满足视觉目标新鲜且可达、`mode == 2`（映射为 `vision.fire`）、
Yaw/Pitch 误差均不超过 0.01 rad、摩擦轮到速和热量余量。摩擦轮目标为左 +600、右 -600 rad/s，
拨弹目标为输出轴 -8 rad/s（当前机构的进弹方向）；参数集中在 `cfg::shooter`，瞄准误差范围由 `cfg::gimbal.aim_tolerance` 配置。

一发开始时记录两轮实际速度的绝对值，随后分别维护峰值。任一轮相对本次峰值掉速达到
`fric_drop`（当前 6 rad/s）即结束这一发，检测到掉速的本周期拨弹输出为零；下周期重新满足启动条件
即可开始下一发。进行中的一发不因视觉 mode 或瞄准误差变化而取消；整体失能、遥控失联、电机异常、
换头或热量失效等仍按原有逻辑中止拨弹。

### 线程、采样与同步约定

- `app.cpp` 初始化 topics、注册 Vision 接收回调，创建四个 `TX_DONT_START` 应用任务；
  按 `user_config::ahrs_device` 启动 BMI088/DMIMU，配置了裁判串口时启动 referee 服务，
  最后启动 Input、Gimbal、Chassis、Vision。应用任务在依赖初始化成功前不运行。
  空的 Debug、UI 入口不加入构建。
  现有 `build_config.hpp` 中 Debug/UI 开关仍需在对应实现完成后接入。
- 调度参数在 `cfg::gimbal_thread/chassis_thread/input_thread/vision_thread`；
  前三个默认周期 1 tick，Vision 每次发送后休眠 2 ticks。
  Input 优先级为 3，控制任务为 4，同为就绪态时先聚合输入；输入栈为 4096 字节。
  这是名义调度间隔，不是硬实时测量结果；`dt_s` 使用实际经过时间。
- `now_ms`、所有 `received_ms` 使用 `HAL_GetTick()` 的同一毫秒时钟。
  读取缓存不能刷新源数据时间；电机快照时间与 IMU、Vision 各自接收时间分别保留。
- 硬件适配方发布 `gimbal_feedback`（`gimbal_sample`）和
  `chassis_feedback`（`chassis_sample`），每个 topic 仅一个写入者。
  输入发布者在任务上下文发布完整副本，不能在 ISR 使用依赖 mutex 的 `msg::topic`。
  `gimbal_sample` 仅含云台及三个发射电机反馈，裁判字段由 Input 填写。
  Input 读取 `gimbal_feedback` 处理换头，并把 Yaw 机械反馈及原快照时间传给底盘的
  `yaw` 和 `yaw_received_ms`。Debug 订阅两组反馈，Input 无需订阅 `chassis_feedback`。
  Input 发布的 `gimbal_inputs/chassis_inputs` 保留本地电机字段的默认值。
  控制任务读取公共输入后，在本地填写电机反馈和 `now_ms/dt_s`。
  `received_ms` 记录本轮电机采样开始时间，单个电机的 CAN 反馈是否超时由驱动判断。
- `msg` 的 mutex 只保护快照复制，不跨越控制计算；忙时保留旧快照，由时间检查判断能否继续使用。
  `gimbal_outputs/chassis_outputs` 目前用于结果观察，发布竞争允许跳过一次；
  接电机时应在各自控制线程直接应用本周期输出，不将这些无时戳的缓存当成可靠电机发送队列。
- Input 独占 VT03 UART RX，复用原有 `remotes::receiver`，不修改 devices 或新增遥控线程。
  端口使用 `user_config::vt03_uart`，复制 `vt03_line` 后按 app 的 `cfg::vt03_baud_rate`
  覆盖波特率，默认 921600、8N1。静态 DMA 缓冲和 receiver 持续存活至固件结束。
  原 receiver 的 `read(value, now_ms, timeout_ms)` 返回在线状态，可能重复返回缓存。
  app 通过已有 Decode 模板参数调用 VT03 解码器；每次成功解码才增加 `sequence` 并调用
  `remote::controller::on_frame()`。该回调在 Input 线程、原 receiver 恢复中断后执行，
  不是 UART ISR。`received_ms` 是解析时刻，不是物理收包时刻，空轮询不更新时间或重放鼠标。
  每周期只调用一次 `update()` 推进速度斜坡；沿用原 receiver 的队列、临界区和超时语义，
  不新增应用关中断操作或溢出／断流保护。失联阈值使用 `remoter.offline_timeout_ms`。
  正常静默不重启 UART；启动/RX 错误按 `cfg::remote_retry_ms` 重试。原 `start()` 不清缓存，
  因此必须成功停止 RX 后，才在原地重建 receiver 并启动，不分配堆内存。
- Input 中的遥控映射使用累计鼠标位移，两条下游控制链频率不同时不会重复消费同一事件。
  新解锁会话重新建立累计量基线；发射状态由 Input 持有并发布，控制任务不重复处理 fn2 边沿。
  R 按下事件保留至本周期映射完成，不因同批收到松开帧而丢失；原始遥控不再使用 latest-value topic。
- IMU 使用 `imu::attitude::state`。姿态、陀螺仪和视觉角度必须先统一到相同坐标系；
  当前 Gimbal 按 ZYX 姿态把机体系角速度换成 Euler 角速度，不能把原始 gyro 分量直接当作轴角速度。
  BMI088/DMIMU 的轴向和安装关系仍需采集方统一。
- 每个电机每轮读取一次完整反馈。管理器执行 `health_tick(dt)` 后，控制任务只更新
  `motor_feedback::state`，复用本轮位置、速度等数据发布快照。
  `cfg::control.feedback_timeout_ms` 仅用于电机快照，保留当前 `UINT32_MAX` 设置。
  发射的 `heat_valid` 由裁判链路在线状态和状态包、热量包是否已收到决定，
  `heat_sequence` 只在新热量观测时变化。本地按开始拨弹预扣热量，取消/失能不退还未确认的预扣。
- 角度、角速度、角加速度单位为 rad、rad/s、rad/s²；平移为 m/s。
  `pid_axis` 配置采用连续时间增益，调用现有 PID 时转换为 `ki * dt_s`、`kd / dt_s`，
  不能不换算就复制旧的离散 `ki/kd`。
  `current/voltage` 保留驱动原始命令单位，不是 A/V；执行端须选电机支持的模式。
  当前 DJI 驱动不支持 `torque` 模式。

### 必要保护与待接入项

固定配置只在 `robot_config.hpp` 旁检查会导致除零、非法输出模式或关键范围矛盾的约束，
控制器不重复校验配置值。运行时保留数据失联/过期、周期超限、非有限外部数据、
机械目标/输出限幅，以及发射到速和热量条件。保护处注明原因，
不检查本模块不使用的反馈字段，不在 Gimbal、Shooter 内重复检查控制周期。
未解锁或数据失效返回 `relax`；视觉失效回到手动目标，不允许启动新一发自动拨弹。

`robot/configs/robot_config.hpp` 中未确认的增益、速度、几何限制保持未使能默认值，
需要实测填写，不能直接上电试转。当前配置为 Shooter FDCAN1、Gimbal FDCAN2、Chassis FDCAN3；
底盘轮序为 LF/LB/RB/RF，云台 ID 和控制协议仍须结合实际电机型号确认后才能接线。

MC02 板载灯按物理接口编号闪烁。1 次为 FDCAN1（发射），2 次为 FDCAN2（云台），
3 次为 FDCAN3（底盘）。红灯表示总线错误，黄灯表示自上次检查以来发送 FIFO 满或
接收丢帧计数增加，蓝灯表示该组至少一台电机离线。同一路同时出现多种异常时，
只显示优先级最高的一种，顺序为红、黄、蓝。

电机采集适配、IMU/视觉坐标对齐、电机模式适配、轮速闭环和功率限制、
实际 CAN 发送仍是后续工作；
当前没有新增统一 Motor Thread。

### 裁判数据接入

`TaskInput.cpp` 内部的 `update_referee()` 读取 `GameRobotStatus_t`、`PowerHeatData_t` 和
`ShootData_t`，映射热量、热量上限、冷却速率，以及视觉需要的目标颜色和弹速。
当前使用 17 mm 发射机构 1；底盘功率控制尚未实现，不添加未使用的裁判底盘字段。

- 仅使用 `configs/user_config.json` 的 `referee.offline_timeout_ms`，当前为 1000 ms。
  模块计算 `referee::read().online`，应用不再为各类型数据设置超时。
  热量许可要求链路在线且已收到 `GameRobotStatus_t` 和 `PowerHeatData_t`；
  链路在线时保留各类型的最新值，其他合法帧也可维持在线。
- `heat_sequence` 直接使用 `PowerHeatData_t` 的更新序号。
- `ShootData` 非周期发送，不因停止射击单独判定过期；裁判在线且缓存的最新 `ShootData` 属于
  17 mm 发射机构 1（`shooter_id == 1 && bullet_type == 1`）时，Input 提供其弹速，否则提供不可用值。
  遥测使用 `cfg::vision_default_bullet_speed`，默认 23.5 m/s；实测弹速为有限正数时优先使用实测值。
  首帧遥测不等待裁判弹速、机器人 ID 或实发统计。44 字节协议保留 `bullet_count` 字段，当前固定为 0。
- `robot_id` 为 1～9 时 `detect_color = true`，表示检测蓝方；其余 ID 为 false，表示检测红方。
  未识别或尚未收到机器人 ID 不阻止遥测发送。
- 串口由 referee 服务独占 RX。当前 H723 CubeMX 中 USART1 为 921600，现场接标准裁判链路前
  仍需把板级串口配置调整为对应波特率并重新生成；本次架构调整未修改硬件串口配置。

### Vision USB 接入

`robot/Service/vision_protocol.hpp` 保持纯协议：28 字节命令的组帧、CRC/有限数检查和 44 字节遥测编码。
`vision.hpp` 声明消息与服务接口，`ServiceVision.cpp` 实现接收回调、`make_telemetry()` 和发送线程。
协议头不依赖控制器、msg 或 ThreadX，协议测试可以独立运行。

```text
BSP usb_rx → receive / vision_parser → vision::targets → TaskInput → gimbal_inputs
TaskInput → make_telemetry → vision::telemetry → Vision 线程 → USB TX
```

曲线 8 读取 `robot::vision::targets.data_` 中最后一次成功发布的接收数据，
从上到下分别显示 Yaw/Pitch 角度（rad）、角速度（rad/s）和角加速度（rad/s²）。
断流后缓存保留原值；`sequence` 和 `received_ms` 用于判断是否有新帧及接收时间。

- `vision::init()` 由 `app_start()` 在调度前调用，初始化两个 topic 并注册 `on_rx()`。
  BSP 已创建唯一 USB RX 线程，回调在它的 2048 字节栈上执行；应用不能再调用 `read/poll`，
  其他服务也不能争用此 CDC 的 RX 回调或 TX 字节流。收发服务持续到固件结束，不支持外部终止线程。
- 回调独占解析器，支持分片、粘包、损坏帧重同步；字节间隔达到
  `cfg::gimbal.vision_timeout_ms` 时清除半包。回调数据只在调用期间有效。
  每个校验成功的命令增加 `sequence`，`received_ms` 是实际解码时的 HAL 毫秒时间。
  `mode == 2` 转为 `target.fire`；其余模式不授予开火权限，沿用参考工程的判断。
- 接收的六个运动字段保留 rad、rad/s、rad/s² 原值。视觉端必须与当前 Gimbal 使用同一坐标系；
  旧控制器的 Pitch 位置取负、速度不取负和加速度前馈取负属于旧控制律约定，没有复制到新接口。
  视觉角度、速度和加速度原值进入跟踪参考。视觉 Yaw 前馈通过
  `cfg::gimbal.yaw_vision_ff_velocity_weight` 和 `yaw_vision_ff_acceleration_weight` 分别加权，
  默认 1.0 和 0.8，与 big_head_lqr 的 Yaw 前馈接入系数一致；不改变速度反馈目标、
  Pitch 前馈或手动控制。
  Gimbal 仍负责目标超时、获取角度范围、机械限位和瞄准许可。
- `make_telemetry(const gimbal_input&)` 是无共享状态的转换函数，由 TaskInput 每周期调用。
  Input 仅填写 `vision_feedback.detect_color/bullet_speed`；裁判实测弹速不可用、非有限或非正数时，
  构造遥测使用默认 23.5 m/s，弹速单位为 m/s。线上 `bullet_count` 固定为 0，不参与发送许可。
  `detect_color` 是上位机要检测的颜色，采集适配层负责从己方颜色转换。
- 构造遥测时检查 IMU 在线/阶段/时间和发送数值，不检查未使用的电机时间，使用当前姿态的 WXYZ 四元数，
  将连续 `total_yaw` 和物理 Pitch 对应的 `roll` 转为度，角速度使用机体系
  `gyro.z/gyro.x`（rad/s）。四元数仍为 IMU 原始姿态。遥测 `mode` 保持 1，`reset_tracker` 保持 false；
  时间戳与序号沿用源姿态，读取缓存不产生新的观测。
- TaskInput 只发布有效遥测；IMU 在线、处于 running 阶段、数据新鲜且发送数值有限时即可产生首帧，
  裁判离线、尚未取得实测弹速或 ID 未识别均不阻止发送。
  TX 首次取得有效快照后保留最后一份数据并重复发送，包括后续传感器间断和 USB 重连；
  这是参考协议的保留行为，44 字节线上报文没有陈旧标志。业务若需停止发送可发布 `valid = false`。
- 发送线程先读取本地副本，再编码和 `write()`，不会在 USB 等待期间持有消息锁。
  `vision_write_timeout_ms` 为 `UINT32_MAX`，在本工程 1000 ticks/s 配置下映射为 `TX_WAIT_FOREVER`。
  主机未取数据时可等待在 USB 发送线程内，不占用 Input 或控制线程。
  每次发送后休眠 `vision_thread.period_ticks`，实际间隔包括发送耗时，不承诺严格 500 Hz。
  完整检查返回状态与发送长度，失败/部分发送计数保留供调试，下轮重新读取并编码快照。
- `msg::topic` 使用 mutex 和 `TX_NO_WAIT`，只保留最新值；读忙时使用本地旧快照，
  接收发布忙时计数并允许丢一帧，由消费者时间检查限制旧目标使用期限，不保证逐帧交付。
  ServiceVision 没有 PRIMASK 或 `__disable_irq()`；USB BSP 超时收尾及 ThreadX/USBX 内部
  的既有中断保护不在本次应用迁移范围内，不能将整个调用链描述为完全不屏蔽中断。

### 验证

业务测试使用真实生产类型和源文件，不需要连接硬件：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File app/tests/run_control_tests.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File app/tests/run_control_tests.ps1 -KeyboardControl
powershell -NoProfile -ExecutionPolicy Bypass -File app/tests/run_vision_tests.ps1
cmake --build --preset h723_mc02
```

测试脚本需要已配置的固件编译数据库和本机 g++；可通过 `-Compiler`、`-CompileDatabase` 指定路径。
覆盖遥控边沿、累计事件、串级 PID/前馈、Fold 与 Pitch 联动、Pitch 限位、视觉开火许可、热量/摩擦轮掉速、
两条控制链独立失效、遥测坐标/单位转换、实测弹速优先与默认弹速回退、固定弹数字段与毫秒计数回绕。
控制超时测试使用独立的 50 ms 参数，
不改变机器人当前关闭电机快照超时的设置。
脚本同时运行 `input_test.cpp`：使用真实 Input 循环和 msg 复制，验证源时间戳、遥控映射、
裁判统一在线状态、无裁判或启动缺包时生成首帧，以及弹速缓存与离线回退；
可用 `-Suite control/input` 单独运行。
`input_test.cpp` 还运行实际 `vision_thread_entry()` 循环，以桩替代 USB 写入、连接状态和 sleep，
验证 44 字节报文、`UINT32_MAX` 超时参数、无新快照时续发及断连重连后恢复发送。
主机测试用最小 HAL 声明替代芯片寄存器头，并替代时钟、mutex 和 referee 数据源；
不模拟真实调度、锁竞争或 UART 解析，也不验证实际 USB 传输。其余运行时桩被调用即失败。
协议脚本仅依赖主机 g++，覆盖分片/粘包、CRC/非有限数拒收、重新同步、固定布局和 fast-math 编译。
USB 枚举、收发、部分写、主机停读、拔插恢复及新旧坐标方向仍需上板验证。

## 1. Architecture Overview

### 1.1 Overall Architecture

应用层（App）位于整个机器人软件架构的最上层，负责组合底层设备、通信服务、控制算法和 RTOS 任务，形成完整的机器人应用。

整体依赖关系：

```text
                           Application
                                │
                              App
                                │
                 ┌──────────────┼──────────────┐
                 │              │              │
            Components        Robot         Modules
                 │              │              │
          ┌──────┴──────┐       │         Services
          │             │       │
        Omni         Gimbal     │
          │             │       │
          └─────────────┴───────┘
                                │
                             Devices
                                │
                           BSP / Boards
                                │
                              HAL
                                │
                              Libs
```

各层职责：

| Layer | Responsibility |
|---|---|
| App | 应用初始化、依赖组合、线程创建 |
| Components | 可复用算法与控制组件 |
| Robot | 当前机器人业务逻辑、控制任务与配置 |
| Modules | 可复用功能服务，如 IMU、Referee、通信服务 |
| Devices | 电机、遥控器、传感器等硬件抽象 |
| BSP / Boards | 板级硬件资源、外设配置与适配 |
| Libs | 通用数学、通信、数据结构及基础工具 |

**依赖原则：上层使用下层，下层不依赖上层。**

---

## 2. Core Design Principles

### 2.1 Thread ≠ Module ≠ Device

三者必须明确区分：

- **Thread**：独立的实时执行上下文。
- **Module**：可复用的功能服务。
- **Device**：硬件抽象接口。

一个 Device **不因为存在就必须拥有一个 Thread**。

例如：

```text
Chassis Control Thread
        │
        ▼
   Chassis Motor
      Device
        │
        ▼
       CAN3
```

这里 `Motor` 是 Device，而不是 `Motor Thread`。

只有当某个功能具有独立的调度需求时，才创建独立 Thread。

---

### 2.2 Control 与 Thread 分离

核心原则：

> **Control 决定“怎么算”，Thread 决定“什么时候算”。**

例如：

```text
Chassis Control
    │
    ├── Omni Kinematics
    ├── PID
    ├── Power Limit
    │
    ▼
Motor Command
```

而：

```text
Chassis Control Thread
    │
    ├── 周期调度
    ├── 读取状态
    ├── 调用 Controller
    └── 输出 Command
```

控制算法本身尽量不依赖 ThreadX、HAL 和具体硬件。

---

### 2.3 Thread 数量由实时需求决定

不要遵循：

```text
一个功能 = 一个线程
```

而应遵循：

```text
一个独立实时执行需求 = 一个线程
```

例如：

- Chassis Control：需要 1 kHz 实时控制 → 独立线程。
- Gimbal Control：需要 1 kHz 实时控制 → 独立线程。
- PowerManager：只是控制中的一部分 → 不需要独立线程。
- ServiceAlive：低频健康检查 → 通常不需要独立线程。
- Debug：低优先级持续输出 → 可以独立线程。
- UI：低频持续更新 → 可以独立线程。

---

## 3. Directory Structure

推荐：

```text
app/
├── CMakeLists.txt
├── README.md
│
├── components/
│   ├── omni/
│   │   ├── include/
│   │   └── src/
│   │
│   └── gimbal/
│       ├── include/
│       └── src/
│
└── robot/
    ├── app.cpp
    │
    ├── configs/
    │   ├── build_config.hpp.in
    │   ├── thread_config.hpp
    │   └── robot_config.hpp
    │
    ├── control/
    │   ├── chassis/
    │   │   ├── chassis_control.hpp
    │   │   └── chassis_control.cpp
    │   │
    │   ├── gimbal/
    │   │   ├── gimbal_control.hpp
    │   │   └── gimbal_control.cpp
    │   │
    │   └── control_types.hpp
    │
    ├── vision/
    │   ├── protocol.hpp
    │   ├── protocol.cpp
    │   └── vision_thread.cpp
    │
    └── tasks/
        ├── chassis_control_thread.cpp
        ├── gimbal_control_thread.cpp
        ├── ui_thread.cpp
        ├── debug_thread.cpp
        └── system_threads.cpp
```

不要求所有功能立即拆成上述形式。

文件划分应该根据代码复杂度和职责进行，而不是为了形式上的整齐强制拆分。

---

## 4. `app.cpp`

`app.cpp` 是整个应用的 **Composition Root**。

主要负责：

- 初始化应用所需的设备和服务。
- 初始化 Controller。
- 创建 ThreadX 线程。
- 管理线程对象和线程 Stack。
- 根据编译配置创建可选线程。
- 检查初始化和线程创建结果。

不负责：

- 控制算法。
- 协议解析。
- 复杂业务逻辑。
- 长时间运行的控制循环。

推荐结构：

```text
app.cpp
│
├── 初始化 Devices / Modules
├── 初始化 Controllers
├── 创建 Chassis Control Thread
├── 创建 Gimbal Control Thread
├── 创建其他可选 Thread
└── 启动应用
```

---

# 5. Components

`components/` 用于放置可跨机器人复用的算法和控制组件。

当前主要包括：

```text
components/
├── omni/
└── gimbal/
```

### 5.1 Omni

负责：

- 全向轮运动学。
- 逆运动学。
- 轮速分配。
- 底盘几何相关计算。

例如：

```text
Robot Velocity
      │
      ▼
Omni Kinematics
      │
      ▼
Wheel Velocity
```

Omni 不应该知道：

- M3508 的 CAN ID。
- 当前机器人使用哪一个 CAN。
- ThreadX。
- UART / CAN API。
- 当前机器人模式。

---

### 5.2 Gimbal

负责可复用的云台控制算法，例如：

- Yaw / Pitch 控制。
- PID。
- Feedforward。
- ESO。
- 状态预测。
- 坐标转换。

Gimbal Component 不应该直接：

```cpp
CAN_Send(...);
```

而应该产生：

```cpp
gimbal_command
```

由 Robot 层负责连接到具体 Motor Device。

---

## 6. Robot Control Architecture

机器人控制由两个主要实时控制线程组成：

```text
                         Robot State
                              │
                 ┌────────────┴────────────┐
                 │                         │
                 ▼                         ▼
         Chassis Control             Gimbal Control
             Thread                      Thread
              1 kHz                       1 kHz
                 │                         │
                 ▼                         ▼
          Omni / PID                 Yaw / Pitch
                 │                         │
                 ▼                         ▼
        Chassis Motor Device      Gimbal Motor Device
                 │                         │
                CAN3                      CAN2
```

### 6.1 Chassis Control Thread

负责底盘实时控制。

典型流程：

```text
Chassis Control Thread
        │
        ▼
Read Robot State
        │
        ├── Remote
        ├── IMU
        ├── Wheel Feedback
        ├── Referee
        └── Power State
        │
        ▼
Mode Management
        │
        ▼
Omni Kinematics
        │
        ▼
PID / Controller
        │
        ▼
Power Limiting
        │
        ▼
Chassis Motor Command
        │
        ▼
Chassis Motor Device
        │
        ▼
CAN3
```

负责：

- 底盘模式。
- 遥控器输入。
- 全向轮运动学。
- 轮速控制。
- 功率限制。
- 底盘电机目标生成。
- 底盘电机发送。

不负责：

- 云台控制。
- Vision 协议解析。
- Debug 输出。
- UI 绘制。

---

### 6.2 Gimbal Control Thread

负责云台实时控制。

典型流程：

```text
Gimbal Control Thread
        │
        ▼
Read Robot State
        │
        ├── IMU
        ├── Gimbal Encoder
        ├── Vision
        └── Remote
        │
        ▼
Target / Mode Management
        │
        ▼
Yaw / Pitch Controller
        │
        ├── PID
        ├── Feedforward
        └── Prediction / ESO
        │
        ▼
Gimbal Motor Command
        │
        ▼
Gimbal Motor Device
        │
        ▼
CAN2
```

负责：

- Yaw / Pitch 控制。
- 云台模式。
- Vision 目标使用。
- IMU 状态使用。
- 编码器反馈。
- PID / FF / ESO 等控制算法。
- 云台电机目标生成。
- 云台电机发送。

不负责：

- 底盘运动学。
- UI。
- Debug。
- Referee 协议解析。

---

## 7. Motor Architecture

### 7.1 Motor 是 Device，而不是 Thread

Motor Device 负责：

- 电机对象。
- 电机 ID。
- CAN Frame 编码。
- 电机反馈解析。
- CAN TX / RX 接口。

例如：

```text
devices/
└── motor/
    ├── motor.hpp
    └── motor.cpp
```

控制线程直接调用：

```cpp
chassis_motor.send(command);
```

或：

```cpp
gimbal_motor.send(command);
```

不需要：

```text
Control
   ↓
Command Queue
   ↓
Motor Thread
   ↓
CAN
```

除非未来确实出现独立的 Motor Output 调度需求。

---

### 7.2 为什么不需要 Motor Thread

假设底盘和云台使用独立 CAN：

```text
Chassis Control ──> Chassis Motor ──> CAN3

Gimbal Control ───> Gimbal Motor ───> CAN2
```

两个控制器没有竞争同一 CAN TX 资源，因此没有必要再增加一个统一 Motor Thread。

如果 CAN Driver 本身使用：

- TX FIFO。
- Mailbox。
- Interrupt。
- DMA。

那么：

```cpp
motor.send(command);
```

通常只是将数据提交给 CAN 外设，不需要 Control Thread 阻塞等待整个 CAN 帧发送完成。

---

### 7.3 什么时候需要 Motor Output Thread

只有出现明确的独立调度需求时才考虑。

例如：

```text
Chassis ──┐
Gimbal ───┼── Shared CAN
Debug ────┘
```

或者需要：

- 统一输出时序。
- 多控制器共享一个 CAN Bus。
- CAN Bandwidth Management。
- TX Queue。
- Frame Priority。
- 多 CAN Bus 聚合。
- 独立输出周期。

此时可以引入：

```text
Controller
    │
    ▼
Motor Command Buffer
    │
    ▼
Motor Output Service
    │
    ▼
CAN
```

但这是**具体需求驱动的设计**，不是默认架构。

---

# 8. Thread Architecture

### 8.1 Thread Overview

| Thread / Service | 独立 Thread | 典型频率 | 主要职责 |
|---|---:|---:|---|
| Chassis Control | ✅ | 1 kHz | 底盘控制与电机输出 |
| Gimbal Control | ✅ | 1 kHz | 云台控制与电机输出 |
| IMU | 视 Module 实现 | 传感器周期 | 采样与姿态估计 |
| Remoter | 视实现 | 事件 / 短周期 | 遥控器接收 |
| Referee | 视实现 | 事件 / 短周期 | 裁判系统通信 |
| Vision | 视实现 | 按通信需求 | 视觉通信 |
| Debug | ✅ 可选 | 10–50 Hz | 调试输出 |
| UI | ✅ 可选 | 10–20 Hz | UI 更新 |
| ServiceAlive | ❌优先 | 50–100 Hz | 服务健康检查 |
| PowerManager | ❌ | 随 Control | 功率管理 |
| Motor | ❌默认 | — | Device，不单独建线程 |

频率只是设计参考，最终应根据实际 WCET、通信负载和实时性测试确定。

---

## 9. IMU

IMU 如果已经由 Module 管理，则 Robot App 不应该重新实现 IMU 线程。

负责：

- 传感器采样。
- DMA / SPI / UART 接收。
- AHRS / ESKF。
- 姿态和角速度状态更新。
- 时间戳。
- 在线状态。

Control 只读取：

```text
IMU State
```

而不是直接处理原始 IMU 数据。

---

# 10. Remoter

Remoter 负责：

- DR16 等遥控器数据接收。
- DMA RX-to-IDLE。
- 协议解析。
- 在线检测。
- Remote State 更新。

典型数据流：

```text
UART DMA
   │
   ▼
RX Callback
   │
   ▼
FIFO
   │
   ▼
Remoter Service
   │
   ▼
Remote State
   │
   ├───────────────┐
   ▼               ▼
Chassis Control  Gimbal Control
```

Remoter 不负责：

- 底盘模式决策。
- 云台控制。
- 电机输出。

---

# 11. Referee

Referee Module / Service 负责：

- UART DMA 接收。
- FIFO。
- Frame Parsing。
- CRC8 / CRC16。
- Command ID 解码。
- 数据缓存。
- 在线状态。
- 时间戳。

典型数据：

- Game Status。
- Game Robot Status。
- Power Heat Data。
- Robot Position。
- Buff / Event。
- 其他裁判系统状态。

Referee 负责**通信和数据解析**，不负责底盘功率控制算法。

---

# 12. Vision

Vision 通信分为：

```text
Protocol
```

和：

```text
Vision Thread / Service
```

### 12.1 Protocol

放：

```text
robot/vision/
├── protocol.hpp
└── protocol.cpp
```

负责：

- 数据结构。
- Frame Header。
- Packet Length。
- Byte Layout。
- Encode。
- Decode。
- CRC。
- 数据合法性检查。

协议是通信契约，不应该和 ThreadX 调度逻辑混在一起。

---

### 12.2 Vision Thread

负责：

- USB 通信调度。
- 接收数据。
- 发送 Vision Telemetry。
- 更新 Vision State。

数据流：

```text
Vision Computer
       │
       ▼
    USB RX
       │
       ▼
 USB Driver
       │
       ▼
Vision Protocol
       │
       ├── Decode
       ├── CRC Check
       └── Validation
       │
       ▼
  Vision State
       │
       ▼
Gimbal Control
```

如果 USB Driver / Module 已经拥有独立接收线程，则 Robot App 不应该重复创建无意义的 RX Thread。

---

# 13. ServiceAlive

ServiceAlive 默认不需要独立线程。

如果只是检查：

- IMU 是否在线。
- Remote 是否在线。
- Referee 是否在线。
- Vision 是否超时。
- Motor Feedback 是否更新。
- SuperCap 是否在线。

可以由已有控制线程降频执行。

例如 Control 为 1 kHz：

```cpp
if (++health_counter >= 10)
{
    health_counter = 0;
    update_service_status();
}
```

即：

```text
1 kHz Control
      │
      └── 每 10 次检查一次
                 ↓
               100 Hz
```

如果未来发展为复杂故障诊断、恢复和状态机，再考虑独立 Service。

---

# 14. PowerManager

PowerManager 是**控制逻辑**，默认不是 Thread。

负责：

- 裁判系统功率限制。
- Buffer Energy。
- SuperCap 状态。
- 底盘功率限制。
- 电机输出缩放。
- 功率分配。

推荐：

```text
Chassis Control
      │
      ▼
PowerManager
      │
      ▼
Wheel Command
      │
      ▼
Motor
```

而不是：

```text
PowerManager Thread
      │
      ▼
Chassis Control Thread
```

除非未来 PowerManager 本身拥有独立通信或实时调度需求。

---

# 15. UI

UI 是可选低频线程。

负责：

- 裁判系统图形交互。
- 底盘状态。
- 云台状态。
- 故障状态。
- 超电状态。
- 其他机器人 UI。

UI 不应该修改 Control 内部状态。

推荐：

```text
Robot State
    │
    ▼
UI Thread
    │
    ▼
UI Command
    │
    ▼
Referee TX
```

UI 线程不直接修改控制器。

---

# 16. Debug

Debug 是可选低优先级线程。

负责：

- Debug 数据。
- Telemetry。
- 控制周期统计。
- CPU / Stack 使用情况。
- 故障信息。
- 调试变量。

推荐：

```text
Robot State
    │
    ▼
Debug Snapshot
    │
    ▼
Debug Thread
    │
    ▼
USB / UART
```

Debug 不应该直接修改 Control 状态。

---

# 17. Configuration Management

配置按职责管理。

推荐：

```text
robot/configs/
├── build_config.hpp.in
├── thread_config.hpp
└── robot_config.hpp
```

### 17.1 Build Configuration

`build_config.hpp.in`：

```cpp
#pragma once

#cmakedefine01 ENABLE_UI
#cmakedefine01 ENABLE_DEBUG
```

使用：

```cpp
#if ENABLE_UI
```

而不是：

```cpp
#ifdef ENABLE_UI
```

因为 `ENABLE_UI` 是明确的 0 / 1 配置。

CMake 同时应该根据功能开关决定是否编译对应源文件。

---

### 17.2 Thread Configuration

例如：

```cpp
#pragma once

#include "tx_api.h"

namespace robot::cfg::threads
{

struct thread_config
{
    ULONG stack_size_bytes;
    UINT priority;
    UINT preemption_threshold;
};

inline constexpr thread_config chassis_control{
    2048,
    5,
    5
};

inline constexpr thread_config gimbal_control{
    2048,
    5,
    5
};

inline constexpr thread_config debug{
    2048,
    10,
    10
};

inline constexpr thread_config ui{
    2048,
    10,
    10
};

}
```

具体 Stack 和 Priority 必须根据实际系统测量确定。

---

### 17.3 Robot Configuration

放置当前机器人实例相关参数：

- Omni 几何尺寸。
- Wheel Radius。
- Motor ID。
- PID。
- Gimbal 参数。
- Chassis 参数。
- Power Limit。
- 运行限制。

这些参数属于当前机器人，不应该放进通用 Component。

---

# 18. Constants

公共数学常量应该复用已有 Lib。

例如：

```text
libs/math/include/constants.hpp
```

放置：

- $\pi$
- $2\pi$
- 角度 / 弧度转换常量
- 其他通用数学常量

不要在 App 中重复：

```cpp
constexpr float pi = 3.1415926f;
```

协议常量则放在对应 Protocol：

```text
vision/protocol.hpp
```

例如：

- Frame Header。
- Packet Size。
- Command ID。
- CRC 参数。

机器人参数放：

```text
robot/configs/
```

线程参数放：

```text
robot/configs/thread_config.hpp
```

原则：

> **通用数学常量、协议常量、机器人参数、Build 配置、Thread 配置分别管理。**

---

# 19. Communication Protocol Rules

协议定义和线程实现必须分离。

例如：

```text
robot/vision/
├── protocol.hpp
├── protocol.cpp
└── vision_thread.cpp
```

`protocol.hpp / protocol.cpp`：

```text
数据结构
Frame Layout
Encode
Decode
CRC
Validation
```

`vision_thread.cpp`：

```text
通信调度
接收
发送
状态更新
```

不要直接将 C++ Struct 的内存布局作为协议发送：

```cpp
usb_write(&packet, sizeof(packet));
```

除非协议明确规定并且已经验证：

- Alignment。
- Padding。
- Endianness。
- Size。
- ABI。

更推荐显式编码：

```cpp
encode(packet, buffer);
```

---

# 20. Inter-thread Communication

线程之间应该通过明确的数据接口共享状态。

推荐：

```text
                     ┌───────────┐
                     │    IMU    │
                     └─────┬─────┘
                           │
                     IMU State
                           │
        ┌──────────────────┼──────────────────┐
        │                  │                  │
        ▼                  ▼                  ▼
 Chassis Control     Gimbal Control       Debug
        ▲                  ▲
        │                  │
     Remote             Vision
        │                  │
     Referee          Gimbal Encoder
```

基本原则：

> **一个状态应该具有明确的写入者，其他线程通过受控接口读取。**

根据数据类型选择同步机制：

| Mechanism | Use Case |
|---|---|
| Atomic | 简单状态、Flag |
| Mutex | 共享复杂对象 |
| Semaphore | 事件通知 |
| Event Flags | 多事件状态 |
| Message Queue | 完整消息传递 |
| FIFO / SPSC | 字节流 |
| Snapshot / Double Buffer | 高频状态共享 |

---

## 21. Control State 与 Command

建议区分：

```text
State
```

和：

```text
Command
```

例如：

```cpp
struct chassis_state
{
    float vx;
    float vy;
    float wz;

    float wheel_speed[4];

    bool remote_online;
};

struct chassis_command
{
    float wheel_current[4];
};
```

控制器：

```text
State
  │
  ▼
Controller
  │
  ▼
Command
```

Motor Device：

```text
Command
  │
  ▼
CAN Frame
```

这样可以避免 Control 和 Device 强耦合。

---

# 22. Thread Resource Ownership

Thread Object 和 Stack 必须具有足够长的生命周期。

例如：

```cpp
TX_THREAD chassis_control_thread{};

alignas(ULONG)
uint8_t chassis_control_stack[
    cfg::threads::chassis_control.stack_size_bytes
]{};
```

需要保证 Stack 大小满足 ThreadX 要求。

建议检查：

```cpp
static_assert(
    cfg::threads::chassis_control.stack_size_bytes % sizeof(ULONG) == 0
);
```

线程创建时不要忽略返回值：

```cpp
UINT status = tx_thread_create(...);

if (status != TX_SUCCESS)
{
    // Handle startup failure
}
```

---

# 23. ThreadX Priority

ThreadX 中：

> **Priority 数字越小，优先级越高。**

初步设计：

```text
High
 │
 ├── Chassis Control
 ├── Gimbal Control
 └── IMU
 │
 ├── Remote
 ├── Referee
 └── Vision
 │
 ├── ServiceAlive
 │
 └── Debug / UI
Low
```

实际 Priority 必须根据：

- WCET。
- 周期。
- 数据依赖。
- 中断延迟。
- 系统负载。

进行调整。

默认：

```cpp
preemption_threshold = priority;
```

只有明确需要限制抢占时才调整 Preemption Threshold。

---

# 24. Thread Startup

Control Thread 不应该在系统依赖尚未初始化时提前运行。

推荐：

```text
System Init
    │
    ├── Devices
    ├── Modules
    ├── Controllers
    └── Shared State
    │
    ▼
Create All Threads
    │
    ▼
Check Creation Results
    │
    ▼
Start Control Threads
```

可以先：

```cpp
TX_DONT_START
```

创建线程，完成全部初始化后再统一：

```cpp
tx_thread_resume(...)
```

避免出现：

```text
Chassis Thread
     ↓
读取 IMU
     ↓
IMU 还没初始化
```

---

# 25. CMake Organization

应用层可以使用 `INTERFACE` Target 管理源文件和依赖。

例如：

```cmake
add_library(robot_app INTERFACE)

target_compile_features(robot_app INTERFACE
    cxx_std_17
)

target_include_directories(robot_app INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(robot_app INTERFACE
    modules
    devices
)

target_sources(robot_app INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/robot/app.cpp"

    "${CMAKE_CURRENT_SOURCE_DIR}/robot/control/chassis/chassis_control.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/robot/control/gimbal/gimbal_control.cpp"

    "${CMAKE_CURRENT_SOURCE_DIR}/robot/tasks/chassis_control_thread.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/robot/tasks/gimbal_control_thread.cpp"

    "${CMAKE_CURRENT_SOURCE_DIR}/robot/vision/protocol.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/robot/vision/vision_thread.cpp"
)
```

可选功能：

```cmake
if(ENABLE_UI)
    target_sources(robot_app INTERFACE
        "${CMAKE_CURRENT_SOURCE_DIR}/robot/tasks/ui_thread.cpp"
    )
endif()

if(ENABLE_DEBUG)
    target_sources(robot_app INTERFACE
        "${CMAKE_CURRENT_SOURCE_DIR}/robot/tasks/debug_thread.cpp"
    )
endif()
```

根目录：

```cmake
add_subdirectory(devices)
add_subdirectory(modules)
add_subdirectory(app)

target_link_libraries(${PROJECT_NAME} robot_app)
```

依赖关系：

```text
Firmware
    │
    ▼
robot_app
    │
    ├── components
    ├── modules
    └── devices
          │
          ▼
      BSP / Boards
```

根 CMake 不需要重复维护 App 内部依赖。

---

# 26. File Organization Rules

不要求：

```text
one thread = one file
```

而应该根据代码复杂度拆分。

推荐：

```text
control/
├── chassis/
│   ├── chassis_control.hpp
│   └── chassis_control.cpp
│
└── gimbal/
    ├── gimbal_control.hpp
    └── gimbal_control.cpp

tasks/
├── chassis_control_thread.cpp
├── gimbal_control_thread.cpp
├── ui_thread.cpp
├── debug_thread.cpp
└── system_threads.cpp
```

简单功能可以合并：

```text
system_threads.cpp
```

例如：

- ServiceAlive。
- 简单系统监测。
- 简单低频任务。

当某个功能明显变复杂，再独立拆分。

**不要为了“一个线程一个文件”制造大量只有十几行代码的文件。**

---

# 27. Reliability

Control 必须考虑以下情况：

- IMU 尚未完成初始化。
- Remote 离线。
- Referee 数据过期。
- Vision 数据过期。
- Motor Feedback 超时。
- SuperCap 通信异常。
- 可选线程创建失败。
- 控制周期超时。

核心控制链路不应该依赖：

- Debug。
- UI。
- ServiceAlive。

正常运行。

故障处理应该在控制层制定明确的降级策略，而不是让底层通信线程直接修改电机输出。

---

# 28. Responsibility Boundaries

| Code | Responsibility |
|---|---|
| `app.cpp` | 初始化、资源组合、线程创建 |
| `control/chassis` | 底盘控制算法 |
| `control/gimbal` | 云台控制算法 |
| `chassis_control_thread.cpp` | 底盘控制周期调度 |
| `gimbal_control_thread.cpp` | 云台控制周期调度 |
| `components/omni` | 可复用全向轮运动学 |
| `components/gimbal` | 可复用云台算法 |
| `motor device` | 电机硬件抽象、CAN 编解码 |
| `vision/protocol` | 视觉协议 |
| `vision_thread` | 视觉通信调度 |
| `ui_thread` | UI 更新 |
| `debug_thread` | 调试输出 |
| `configs` | 当前机器人配置 |
| `modules` | 可复用功能服务 |

---

# 29. Avoid These Practices

不要：

- 把所有业务逻辑放进 `app.cpp`。
- 把 Chassis、Gimbal 强行塞进同一个 Control Thread。
- 因为存在 Motor 就创建 `Motor Thread`。
- 让 Control 直接解析 USB / UART 协议。
- 让 Components 依赖 ThreadX / HAL。
- 让 Debug / UI 修改 Control 状态。
- 让多个线程无保护地访问同一个共享对象。
- 让多个线程直接竞争同一个 CAN TX 资源。
- 重复定义公共数学常量。
- 把协议常量和机器人可调参数混在一起。
- 为简单低频任务创建不必要的 Thread。
- 忽略线程创建失败。
- 忽略数据时间戳和在线状态。
- 假设系统启动后所有服务立即有效。

---

# 30. Final Architecture

最终推荐架构：

```text
                               app
                                │
                ┌───────────────┼────────────────┐
                │               │                │
             Modules         Robot          Components
                │               │                │
        ┌───────┼───────┐       │          ┌─────┴─────┐
        │       │       │       │          │           │
       IMU   Remote  Referee    │        Omni        Gimbal
        │       │       │       │
        └───────┴───────┴───────┘
                    │
              Robot State
                    │
          ┌─────────┴─────────┐
          │                   │
          ▼                   ▼
  Chassis Control       Gimbal Control
      Thread                 Thread
       1 kHz                  1 kHz
          │                   │
          ▼                   ▼
   Chassis Controller   Gimbal Controller
          │                   │
          ▼                   ▼
   Chassis Motor        Gimbal Motor
      Device                Device
          │                   │
         CAN3                CAN2


          Low Frequency / Optional
                    │
          ┌─────────┼─────────┐
          ▼         ▼         ▼
         UI       Debug   ServiceAlive
```

核心数据流：

```text
Sensors / Services
        │
        ▼
    Robot State
        │
   ┌────┴────┐
   ▼         ▼
Chassis    Gimbal
Control    Control
   │         │
   ▼         ▼
Command    Command
   │         │
   ▼         ▼
Motor      Motor
Device     Device
   │         │
  CAN3      CAN2
```

---

# 31. Final Design Principles

最终架构遵循以下原则：

1. **App 负责组合，Control 负责决策。**
2. **Chassis Control 与 Gimbal Control 是并列的实时控制任务。**
3. **Control Module 与 Control Thread 分离。**
4. **Motor 是 Device，不是默认 Thread。**
5. **拥有独立硬件资源的控制器可以直接驱动对应 Device。**
6. **只有共享硬件资源或存在独立调度需求时才增加 Output Service / Thread。**
7. **Components 负责可复用算法，不负责硬件和线程调度。**
8. **Modules 负责可复用服务，Robot 不重复实现已有功能。**
9. **Protocol 管理通信契约，Thread 管理通信调度。**
10. **Configs 管理当前机器人实例的配置。**
11. **线程数量由实时需求决定，而不是由功能数量决定。**
12. **文件按照职责和复杂度拆分，而不是机械地一线程一文件。**
13. **共享状态必须具有明确的所有权和同步机制。**
14. **核心控制链路不依赖 Debug、UI 等可选功能。**
15. **控制路径应保持确定性、低延迟、可测试和故障隔离。**

最终目标：

> **让 Chassis、Gimbal 等控制模块能够复用，同时让线程边界真实反映机器人的实时执行结构，而不是为了抽象而抽象。**
