#include "control.hpp"
#include "constants.hpp"

#include <algorithm>
#include <cmath>

namespace robot
{
namespace gimbal
{
namespace
{
constexpr float min_pitch_cos = 0.01f; // Numerical guard for Euler-rate division.

bool read_axes(const imu::attitude::state& attitude, axis_state& yaw, axis_state& pitch)
{
    // Invalid sensor values would poison the reference integrators and PID history.
    if (!std::isfinite(attitude.total_yaw) || !std::isfinite(attitude.pitch) ||
        !std::isfinite(attitude.roll) || !std::isfinite(attitude.gyro.y) ||
        !std::isfinite(attitude.gyro.z))
    {
        return false;
    }

    const float sin_roll = std::sin(attitude.roll);
    const float cos_roll = std::cos(attitude.roll);
    const float cos_pitch = std::cos(attitude.pitch);
    // Euler yaw rate is singular at vertical pitch; division is unusable there.
    if (std::abs(attitude.pitch) >= math::pi / 2.0f || cos_pitch < min_pitch_cos)
    {
        return false;
    }

    // ZYX Euler derivatives; raw body gyro components are not Euler rates.
    // The caller supplies attitude and gyro in the same body-to-world convention.
    yaw = {attitude.total_yaw,
        (sin_roll * attitude.gyro.y + cos_roll * attitude.gyro.z) / cos_pitch};
    pitch = {attitude.pitch, cos_roll * attitude.gyro.y - sin_roll * attitude.gyro.z};
    return std::isfinite(yaw.vel) && std::isfinite(pitch.vel);
}

axis_feedback axis_sample(const axis_state& attitude, const motor_feedback& motor)
{
    return {attitude, {motor.fdb.position, motor.fdb.velocity}};
}

void limit(axis_ref& ref, float minimum, float maximum)
{
    const float position = std::clamp(ref.pos, minimum, maximum);
    // Stop outward feedforward at the pitch stop, not just its position target.
    if (position != ref.pos || 
        (position <= minimum && ref.vel < 0.0f) ||
        (position >= maximum && ref.vel > 0.0f))//越界和恰好在边界仍往外
    {
        ref.vel = 0.0f;
        ref.acc = 0.0f;
    }
    ref.pos = position;
    ref.min_pos = minimum;
    ref.max_pos = maximum;
}

bool valid(const motor_command& command)
{
    const auto& value = command.cmd;
    // An injected control law is a separate boundary; reject invalid actuator data.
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
    : config_(config), yaw_(yaw), pitch_(pitch), fold_(config.fold.mit),
      pitch_hold_(config.fold.pitch_hold)
{
    // Zero placeholders cannot distinguish UP from DOWN or hold either motor.
    const auto& fold = config.fold;
    const float travel = std::abs(std::remainder(fold.up - fold.down, math::two_pi));
    fold_configured_ = fold.mit.kp > 0.0f && fold.pitch_hold.kp > 0.0f &&
                       fold.tolerance >= 0.0f && fold.speed_tolerance >= 0.0f &&
                       fold.release_tolerance >= fold.tolerance && travel > fold.release_tolerance;//HINT：保护，要么放到static_assert
}

motor_command controller::update_fold(bool requested, const feedback& motors, float dt_s)
{
    const auto& fold = motors.fold;
    if (fold.state != motor::state::online || !std::isfinite(fold.fdb.position) ||
        !std::isfinite(fold.fdb.velocity))//HINT: 保护
    {
        return {};
    }

    const auto& cfg = config_.fold;
    // Both DM encoders wrap at +/-pi. Widen the position window after settling.
    const auto settled = [&cfg](const motor_feedback& motor, float target, bool holding)
    {
        const float error = std::abs(std::remainder(motor.fdb.position - target, math::two_pi));
        const float tolerance = holding ? cfg.release_tolerance : cfg.tolerance;
        return error <= tolerance && std::abs(motor.fdb.velocity) <= cfg.speed_tolerance;
    };

    float target = cfg.up;
    if (!requested)
    {
        const bool up = settled(fold, cfg.up, phase_ == fold_phase::up);
        phase_ = up ? fold_phase::up : fold_phase::locked;
    }
    else if (settled(motors.pitch, cfg.pitch_zero, phase_ == fold_phase::lowering))
    {
        phase_ = fold_phase::lowering;
        target = cfg.down;
    }
    else
    {
        // Latch once so the hold target cannot drift while Pitch returns to motor zero.
        if (phase_ != fold_phase::centering)
        {
            fold_wait_pos_ = fold.fdb.position;
            phase_ = fold_phase::centering;
        }
        target = fold_wait_pos_;
    }

    return fold_.update({target}, axis_sample({}, fold), dt_s);
}

result controller::update(const command& command, const imu::attitude::state& attitude,
    const vision::target& vision, const feedback& feedback, uint32_t now_ms, float dt_s)
{
    axis_state yaw{};
    axis_state pitch{};
    const bool command_valid =
        (command.mode == mode::manual || command.mode == mode::autoaim ||
            command.mode == mode::turn) &&
        std::isfinite(command.yaw_rate) && std::isfinite(command.pitch_rate) &&
        std::isfinite(command.yaw_delta) && std::isfinite(command.pitch_delta) &&
        (command.mode != mode::turn || std::isfinite(command.yaw_target));//HINT：保护
    const bool motors_online =
        feedback.yaw.state == motor::state::online && feedback.pitch.state == motor::state::online;
    // A stale/calibrating IMU or offline actuator cannot support closed-loop control.
    // gimbal_control owns cycle-time and motor-snapshot freshness checks.
    if (!command_valid || !attitude.online ||
        attitude.stage != imu::attitude::phase::running ||
        now_ms - attitude.received_ms > config_.attitude_timeout_ms || !motors_online ||
        !read_axes(attitude, yaw, pitch))
    {
        reset(attitude, feedback);
        return {};
    }

    // Only fresh, finite targets in the acquisition window may override manual input.
    const bool target_valid = command.mode == mode::autoaim && vision.valid &&
                              now_ms - vision.received_ms <= config_.vision_timeout_ms &&
                              std::isfinite(vision.yaw) && std::isfinite(vision.yaw_vel) &&
                              std::isfinite(vision.yaw_acc) && std::isfinite(vision.pitch) &&
                              std::isfinite(vision.pitch_vel) && std::isfinite(vision.pitch_acc);//HINT：保护
    const float yaw_error =
        target_valid ? std::remainder(vision.yaw - yaw.pos, math::two_pi) : 0.0f;
    const bool tracking =
        target_valid && std::isfinite(yaw_error) && std::abs(yaw_error) <= config_.acquire_angle;
    const auto next_mode = tracking ? mode::autoaim : mode::manual;
    const bool mode_changed = next_mode != mode_;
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

    result output{};
    output.command.yaw = yaw_.update(yaw_ref_, axis_sample(yaw, feedback.yaw), dt_s);
    if (!valid(output.command.yaw))
    {
        reset(attitude, feedback);
        return {};
    }

    if (!fold_configured_)
    {
        return output;
    }

    const bool was_up = phase_ == fold_phase::up;
    output.command.fold = update_fold(command.fold_requested, feedback, dt_s);
    if (output.command.fold.mode == motor::mode::relax)
    {
        phase_ = fold_phase::locked;
    }

    const auto sample = axis_sample(pitch, feedback.pitch);
    if (phase_ == fold_phase::up)
    {
        if (!was_up || mode_changed)
        {
            pitch_ref_ = {pitch.pos};
            pitch_.reset(sample);
        }
        if (tracking)
        {
            pitch_ref_ = {vision.pitch, vision.pitch_vel, vision.pitch_acc};
        }
        else
        {
            pitch_ref_.vel =
                std::clamp(command.pitch_rate, -config_.pitch_rate_limit, config_.pitch_rate_limit);
            pitch_ref_.pos += pitch_ref_.vel * dt_s + command.pitch_delta;
            pitch_ref_.acc = 0.0f;
        }
        limit(pitch_ref_, config_.pitch_min, config_.pitch_max);
        output.command.pitch = pitch_.update(pitch_ref_, sample, dt_s);
    }
    else
    {
        output.command.pitch = pitch_hold_.update({config_.fold.pitch_zero}, sample, dt_s);
    }

    if (!valid(output.command.pitch))
    {
        reset(attitude, feedback);
        return {};
    }

    const bool reachable = phase_ == fold_phase::up && tracking &&
                           vision.pitch >= config_.pitch_min && vision.pitch <= config_.pitch_max;
    output.state.ready = true;
    output.state.aimed = reachable && std::abs(yaw_error) <= config_.aim_tolerance &&
                         std::abs(vision.pitch - pitch.pos) <= config_.aim_tolerance;
    output.state.fire_allowed = reachable && vision.fire;
    return output;
}

void controller::reset(const imu::attitude::state& attitude, const feedback& motors)
{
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
    phase_ = fold_phase::locked;
}
} // namespace gimbal
} // namespace robot
