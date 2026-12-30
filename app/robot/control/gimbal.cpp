#include "control.hpp"
#include "constants.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#if DEBUG_YAW_ID
#include "configs/robot_config.hpp"
volatile bool yaw_id_run = false;
volatile float yaw_gyro = 0.0f;
#endif

#if DEBUG_ID_PITCH
// DAP writes the request. The Gimbal thread owns experiment state and samples.
volatile bool pitch_id_run = false;
volatile float pitch_gyro = 0.0f;
#endif

#if DEBUG_SINGLE_PITCH_AXIS || DEBUG_SINGLE_YAW_AXIS
#include "../../../tools/wave/sine.hpp"
#endif

#if DEBUG_SINGLE_PITCH_AXIS
volatile float pitch_sine_frequency = 1.0f; // Hz
volatile float pitch_sine_amp = 0.07f;      // rad
#endif

#if DEBUG_SINGLE_YAW_AXIS
volatile float yaw_sine_frequency = 2.0f; // Hz
volatile float yaw_sine_amp = 0.09f;      // rad
#endif

namespace robot
{
namespace gimbal
{
namespace
{
constexpr float min_pitch_cos = 0.01f; // Numerical guard for Euler-rate division.

bool read_axes(const imu::attitude::state& attitude, axis_state& yaw, axis_state& pitch)
{
#if DEBUG_YAW_ID
    yaw_gyro = std::numeric_limits<float>::quiet_NaN();
#endif
#if DEBUG_ID_PITCH
    pitch_gyro = std::numeric_limits<float>::quiet_NaN();
#endif
    // HINT: IMU 非有限值会进入角度积分和 PID 历史。
    if (!std::isfinite(attitude.total_yaw) || !std::isfinite(attitude.pitch) ||
        !std::isfinite(attitude.roll) || !std::isfinite(attitude.gyro.x) ||
        !std::isfinite(attitude.gyro.y) || !std::isfinite(attitude.gyro.z))
    {
        return false;
    }

    const float sin_roll = std::sin(attitude.roll);
    const float cos_roll = std::cos(attitude.roll);
    const float cos_pitch = std::cos(attitude.pitch);
    // HINT: ZYX 欧拉角接近俯仰奇点时无法用 cos(pitch) 换算角速度。
    if (std::abs(attitude.pitch) >= math::pi / 2.0f || cos_pitch < min_pitch_cos)
    {
        return false;
    }

    // ZYX Euler derivatives; raw body gyro components are not Euler rates.
    // The caller supplies attitude and gyro in the same body-to-world convention.
    yaw = {attitude.total_yaw,
        (sin_roll * attitude.gyro.y + cos_roll * attitude.gyro.z) / cos_pitch};
#if DEBUG_YAW_ID
    yaw_gyro = yaw.vel;
#endif
    // The physical Pitch joint rotates about IMU X. For ZYX, roll_dot = wx + sin(pitch)*yaw_dot.
    pitch = {attitude.roll, attitude.gyro.x + std::sin(attitude.pitch) * yaw.vel};
#if DEBUG_ID_PITCH
    pitch_gyro = pitch.vel;
#endif
    return std::isfinite(yaw.vel) && std::isfinite(pitch.vel);
}

axis_feedback axis_sample(const axis_state& attitude, const motor_feedback& motor)
{
    return {attitude, {motor.fdb.position, motor.fdb.velocity}};
}

bool limit_pitch(axis_ref& ref, const axis_feedback& sample, const cfg::gimbal_params& config)
{
    // HINT: 用编码器剩余行程确定当前车身姿态下允许的 IMU 目标范围。
    const float motor = sample.motor.pos;
    const float roll = sample.attitude.pos;
    const float a = roll + config.pitch_direction * (config.pitch_motor_min - motor);
    const float b = roll + config.pitch_direction * (config.pitch_motor_max - motor);
    const float minimum = std::min(a, b);
    const float maximum = std::max(a, b);
    const float position = std::clamp(ref.pos, minimum, maximum);
    const bool reachable =
        position == ref.pos && motor >= config.pitch_motor_min && motor <= config.pitch_motor_max;
    // HINT: 到达边界时同时清除向外的前馈。
    if (position != ref.pos || (position <= minimum && ref.vel < 0.0f) ||
        (position >= maximum && ref.vel > 0.0f))
    {
        ref.vel = 0.0f;
        ref.acc = 0.0f;
    }
    ref.pos = position;
    ref.min_pos = minimum;
    ref.max_pos = maximum;
    return reachable;
}

float ramp(float reference, float target, float step)
{
    // HINT: 四杆无解时保留无效目标，不能让暂停或限速把它变成有效指令。
    if (!std::isfinite(target))
    {
        return target;
    }
    // HINT: 调速为零时暂停斜坡，负数或非有限步长不能作为 clamp 边界。
    if (!std::isfinite(step) || step <= 0.0f)
    {
        return reference;
    }
    return reference + std::clamp(target - reference, -step, step);
}

float linkage_angle(const cfg::fold_params& fold, float position)
{
    const auto& bar = fold.linkage;
    const float input = bar.input_down + (position - fold.down);
    const float x = bar.input * std::cos(input) - bar.ground;
    const float y = bar.input * std::sin(input);
    const float distance_sq = x * x + y * y;
    const float numerator = bar.output * bar.output + distance_sq - bar.coupler * bar.coupler;
    const float denominator = 2.0f * bar.output * std::sqrt(distance_sq);
    // HINT: 无交点或对角线退化时，交给现有 MIT 目标校验拒绝这次输出。
    if (!(denominator > 0.0f && std::abs(numerator) <= denominator))
    {
        return std::numeric_limits<float>::quiet_NaN();
    }
    // 两圆交点中，实车装配对应从对角线顺时针转到输出杆的解。
    return std::atan2(y, x) - std::acos(numerator / denominator);
}

bool valid(const motor_command& command)
{
    const auto& value = command.cmd;
    // HINT: 可替换的轴控制器可能返回无效电机指令。
    switch (command.mode)
    {
        case motor::mode::current:
        case motor::mode::voltage:
            return true;
        case motor::mode::torque:
            return std::isfinite(value.torque);
        case motor::mode::vel:
            return std::isfinite(value.velocity);
        case motor::mode::pos_vel:
            return std::isfinite(value.position) && std::isfinite(value.velocity);
        case motor::mode::mit:
            return std::isfinite(value.position) && std::isfinite(value.velocity) &&
                   std::isfinite(value.torque) && std::isfinite(value.kp) &&
                   std::isfinite(value.kd) && value.kp >= 0.0f && value.kd >= 0.0f;
        default:
            return false;
    }
}
} // namespace

controller::controller(axis_control& yaw, axis_control& pitch, const cfg::gimbal_params& config)
    : config_(config), yaw_(yaw), pitch_(pitch),
      linkage_up_(linkage_angle(config.fold, config.fold.up)),
      linkage_down_(linkage_angle(config.fold, config.fold.down))
{
}

float controller::pitch_during_fold(float position) const
{
    const auto& fold = config_.fold;
    // HINT: 只限制 Fold 的实测行程，靠近 UP 时输出杆会短暂反向。
    const auto [low, high] = std::minmax(fold.up, fold.down);
    const float angle = linkage_angle(fold, std::clamp(position, low, high));
    // HINT: 两个端点的输出杆角度相同时，无法按转角标定 Pitch 行程。
    if (linkage_down_ == linkage_up_)
    {
        return std::numeric_limits<float>::quiet_NaN();
    }
    const float travel = (angle - linkage_up_) / (linkage_down_ - linkage_up_);
    return fold.pitch_zero + travel * (fold.pitch_down - fold.pitch_zero);
}

void controller::set_fold_tuning(const cfg::fold_tuning& tuning)
{
    config_.fold.tuning = tuning;
}

motor_command controller::update_fold(bool requested, const motor_feedback& fold, float dt_s)
{
    // HINT: Fold 编码器无效时不再生成位置指令。
    if (fold.state != motor::state::online || !std::isfinite(fold.fdb.position) ||
        !std::isfinite(fold.fdb.velocity))
    {
        return {};
    }

    const auto& cfg = config_.fold;
    const float target = requested ? cfg.down : cfg.up;
    const auto endpoint = requested ? fold_phase::down : fold_phase::up;
    const float error = std::abs(fold.fdb.position - target);
    // HINT: 低速只用于确认到位，保持期间用位置滞回避免速度噪声切换 Pitch 模式。
    const bool settled =
        phase_ == endpoint
            ? error <= cfg.release_tolerance
            : error <= cfg.tolerance && std::abs(fold.fdb.velocity) <= cfg.speed_tolerance;
    const auto next = settled ? endpoint : fold_phase::moving;
    if (phase_ != next || last_fold_request_ != requested)
    {
        fold_ref_ = fold.fdb.position;
        last_fold_request_ = requested;
        phase_ = next;
    }
    fold_ref_ = ramp(fold_ref_, target, cfg.tuning.speed * dt_s);
    return mit_axis(cfg.tuning.mit).update({fold_ref_}, axis_sample({}, fold), dt_s);
}

result controller::update(const command& command, const imu::attitude::state& attitude,
    const vision::target& vision, const feedback& feedback, uint32_t now_ms, float dt_s)
{
    axis_state yaw{};
    axis_state pitch{};
    // HINT: 无效指令不能进入目标积分。
    const bool command_valid =
        (command.mode == mode::manual || command.mode == mode::autoaim ||
            command.mode == mode::turn) &&
        std::isfinite(command.yaw_rate) && std::isfinite(command.pitch_rate) &&
        std::isfinite(command.yaw_delta) && std::isfinite(command.pitch_delta) &&
        (command.mode != mode::turn || std::isfinite(command.yaw_target));
    const bool motors_online =
        feedback.yaw.state == motor::state::online && feedback.pitch.state == motor::state::online;
    // HINT: 姿态过期或电机离线时停止闭环，周期和反馈时间由 gimbal_control 检查。
    if (!command_valid || !attitude.online ||
        attitude.stage != imu::attitude::phase::running ||
        now_ms - attitude.received_ms > config_.attitude_timeout_ms || !motors_online ||
        !read_axes(attitude, yaw, pitch))
    {
        reset(attitude, feedback);
        return {};
    }

    // HINT: 视觉目标需有效、新鲜且在接管范围内。
    const bool target_valid = command.mode == mode::autoaim && vision.valid &&
                              now_ms - vision.received_ms <= config_.vision_timeout_ms &&
                              std::isfinite(vision.yaw) && std::isfinite(vision.yaw_vel) &&
                              std::isfinite(vision.yaw_acc) && std::isfinite(vision.pitch) &&
                              std::isfinite(vision.pitch_vel) && std::isfinite(vision.pitch_acc);
    const float yaw_error =
        target_valid ? std::remainder(vision.yaw - yaw.pos, math::two_pi) : 0.0f;
    const bool tracking =
        target_valid && std::isfinite(yaw_error) && std::abs(yaw_error) <= config_.acquire_angle;
    const auto next_mode = tracking ? mode::autoaim : mode::manual;
    const bool mode_changed = next_mode != mode_;
#if DEBUG_SINGLE_YAW_AXIS
    if (mode_ == mode::off)
    {
        yaw_wave_phase_ = 0.0f;
        yaw_wave_center_ = yaw.pos;
    }
#endif
    if (mode_changed)
    {
        // Acquiring or losing vision must not restart the mechanical interlock.
        yaw_ref_ = {yaw.pos};
        yaw_.reset(axis_sample(yaw, feedback.yaw));
        mode_ = next_mode;
    }

    if (tracking)
    {
        // Lift wrapped vision yaw onto the continuous IMU yaw branch.
        yaw_ref_ = {yaw.pos + yaw_error, vision.yaw_vel, vision.yaw_acc};
        yaw_ref_.ff_velocity_weight = config_.yaw_vision_ff_velocity_weight;
        yaw_ref_.ff_acceleration_weight = config_.yaw_vision_ff_acceleration_weight;
    }
    else if (command.mode == mode::turn)
    {
        // A persistent target survives skipped snapshots; never add pi on each read.
        // Turn shares manual reference state so completion keeps this world yaw target.
        yaw_ref_ = {command.yaw_target, 0.0f, 0.0f};
    }
    else
    {
        yaw_ref_.vel =
            std::clamp(command.yaw_rate, -config_.yaw_rate_limit, config_.yaw_rate_limit);
        yaw_ref_.pos += yaw_ref_.vel * dt_s + command.yaw_delta;
        yaw_ref_.acc = 0.0f;
    }

#if DEBUG_SINGLE_YAW_AXIS
    const float yaw_frequency = yaw_sine_frequency;
    const auto yaw_sine = wave::sine(yaw_wave_phase_, yaw_frequency, yaw_sine_amp);
    yaw_ref_ = {yaw_wave_center_ + yaw_sine.position, yaw_sine.velocity, yaw_sine.acceleration};
    yaw_wave_phase_ =
        std::remainder(yaw_wave_phase_ + math::two_pi * yaw_frequency * dt_s, math::two_pi);
#endif

#if DEBUG_YAW_ID
    // HINT: The head-relative experiment requires a valid encoder position and speed.
    if (!std::isfinite(feedback.yaw.fdb.position) || !std::isfinite(feedback.yaw.fdb.velocity))
    {
        reset(attitude, feedback);
        return {};
    }
    const auto yaw_experiment = yaw_experiment_.update(yaw_id_run, feedback.yaw.fdb.position,
        feedback.yaw.fdb.velocity, cfg::chassis.yaw_front, dt_s);
    if (yaw_experiment.state != identification::yaw_experiment::phase::idle)
    {
        const auto& reference = yaw_experiment.reference;
        // Lift the encoder target to the nearest continuous IMU yaw branch.
        yaw_ref_ = {yaw.pos + cfg::chassis.yaw_direction *
                                  std::remainder(reference.position - feedback.yaw.fdb.position,
                                      math::two_pi),
            cfg::chassis.yaw_direction * reference.velocity,
            cfg::chassis.yaw_direction * reference.acceleration};
    }
    if (yaw_experiment.reset_pid)
    {
        // HINT: Discard PID history when changing reference ownership.
        yaw_.reset(axis_sample(yaw, feedback.yaw));
    }
#endif
    result output{};
    output.command.yaw = yaw_.update(yaw_ref_, axis_sample(yaw, feedback.yaw), dt_s);
    if (!valid(output.command.yaw))
    {
        reset(attitude, feedback);
        return {};
    }

    const float motor_pos = feedback.pitch.fdb.position;
    // HINT: 编码器无效时不能判断机械限位或初始化 MIT 目标，Yaw 独立运行。
    if (!std::isfinite(motor_pos) || !std::isfinite(feedback.pitch.fdb.velocity))
    {
#if DEBUG_ID_PITCH
        pitch_experiment_.cancel();
#endif
        phase_ = fold_phase::idle;
        return output;
    }

    const auto previous_phase = phase_;
    output.command.fold = update_fold(command.fold_requested, feedback.fold, dt_s);
    // HINT: Fold 离线或 MIT 指令被拒绝时，锁存 Pitch 位置。
    if (output.command.fold.mode == motor::mode::relax)
    {
        phase_ = fold_phase::locked;
    }

    const auto sample = axis_sample(pitch, feedback.pitch);
    bool reachable = false;
    if (phase_ == fold_phase::up)
    {
        if (previous_phase != fold_phase::up || mode_changed)
        {
            pitch_ref_ = {pitch.pos};
            pitch_.reset(sample);
#if DEBUG_SINGLE_PITCH_AXIS
            pitch_wave_phase_ = 0.0f;
            pitch_wave_center_ = pitch.pos;
#endif
        }
        if (tracking)
        {
            pitch_ref_ = {vision.pitch, vision.pitch_vel, vision.pitch_acc};
        }
        else
        {
            // 手动摇杆只移动角度目标，速度环给定由位置环产生。
            const float rate =
                std::clamp(command.pitch_rate, -config_.pitch_rate_limit, config_.pitch_rate_limit);
            pitch_ref_ = {pitch_ref_.pos + rate * dt_s + command.pitch_delta};
        }
#if DEBUG_SINGLE_YAW_AXIS
        pitch_ref_ = {0.0f};
#endif
#if DEBUG_SINGLE_PITCH_AXIS
        const float frequency = pitch_sine_frequency;
        const auto sine = wave::sine(pitch_wave_phase_, frequency, pitch_sine_amp);
        pitch_ref_ = {pitch_wave_center_ + sine.position, sine.velocity, sine.acceleration};
        pitch_wave_phase_ =
            std::remainder(pitch_wave_phase_ + math::two_pi * frequency * dt_s, math::two_pi);
#endif
#if DEBUG_ID_PITCH
        const auto experiment = pitch_experiment_.update(pitch_id_run, motor_pos, sample.motor.vel,
            config_.pitch_motor_min, config_.pitch_motor_max, dt_s);
        if (experiment.state != identification::pitch_experiment::phase::idle)
        {
            // Preserve the normal IMU coordinate system while holding an encoder position.
            pitch_ref_ =
                {pitch.pos + config_.pitch_direction * (experiment.hold_position - motor_pos)};
        }
        if (experiment.state == identification::pitch_experiment::phase::exciting)
        {
            if (experiment.reset_pid)
            {
                pitch_id_center_ = pitch_ref_.pos;
            }
            pitch_ref_ = {pitch_id_center_ + experiment.reference.position,
                experiment.reference.velocity, experiment.reference.acceleration};
        }
        if (experiment.reset_pid)
        {
            // HINT: Discard integral history when entering or leaving the experiment reference.
            pitch_.reset(sample);
        }
#endif
        reachable = limit_pitch(pitch_ref_, sample, config_);
        output.command.pitch = pitch_.update(pitch_ref_, sample, dt_s);

        // HINT: 即使目标已限幅，积分或前馈仍可能向机械限位外施力。
        auto& cmd = output.command.pitch.cmd;
        const float effort = output.command.pitch.mode == motor::mode::current
                                 ? static_cast<float>(cmd.current)
                                 : cmd.torque;
        if ((motor_pos <= config_.pitch_motor_min && effort < 0.0f) ||
            (motor_pos >= config_.pitch_motor_max && effort > 0.0f))
        {
            cmd.torque = 0.0f;
            cmd.current = 0;
            // pitch_.reset(sample);
        }
    }
    else
    {
#if DEBUG_ID_PITCH
        pitch_experiment_.cancel();
#endif
        const auto& fold = config_.fold;
        if (previous_phase != phase_)
        {
            pitch_hold_ref_ = motor_pos;
        }
        if (phase_ != fold_phase::locked)
        {
            const float target = phase_ == fold_phase::down
                                     ? fold.pitch_down
                                     : pitch_during_fold(feedback.fold.fdb.position);
            pitch_hold_ref_ = ramp(pitch_hold_ref_, target, fold.tuning.pitch_speed * dt_s);
        }
        output.command.pitch =
            mit_axis(fold.tuning.pitch_hold).update({pitch_hold_ref_}, sample, dt_s);
    }

    if (!valid(output.command.pitch))
    {
        reset(attitude, feedback);
        return {};
    }

    output.state.ready = true;
    output.state.vision_available = target_valid;
    output.state.aimed = tracking && reachable && std::abs(yaw_error) <= config_.aim_tolerance &&
                         std::abs(vision.pitch - pitch.pos) <= config_.aim_tolerance;
    output.state.fire_allowed = tracking && reachable && vision.fire;
    return output;
}

void controller::reset(const imu::attitude::state& attitude, const feedback& motors)
{
#if DEBUG_YAW_ID
    yaw_experiment_.cancel();
#endif
#if DEBUG_ID_PITCH
    pitch_experiment_.cancel();
#endif
    axis_state yaw{};
    axis_state pitch{};
    // Fault recovery must seed finite history even when the IMU caused the fault.
    if (!read_axes(attitude, yaw, pitch))
    {
        yaw = {};
        pitch = {};
    }
    yaw_ref_ = {yaw.pos, 0.0f, 0.0f};
    pitch_ref_ = {pitch.pos, 0.0f, 0.0f};
    yaw_.reset(axis_sample(yaw, motors.yaw));
    pitch_.reset(axis_sample(pitch, motors.pitch));
    mode_ = mode::off;
    phase_ = fold_phase::idle;
}
} // namespace gimbal
} // namespace robot
