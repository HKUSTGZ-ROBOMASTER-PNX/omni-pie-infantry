#include "control.hpp"
#include "configs/robot_config.hpp"
#include "constants.hpp"

#include <algorithm>
#include <cmath>

namespace robot
{
namespace
{
// Selected circle-intersection branch. Encoder Fold decreases during extension.
bool fold_pitch_target(float encoder, float& target)
{
    if (!std::isfinite(encoder) || encoder < cfg::fold_open_position - cfg::fold_tolerance ||
        encoder > cfg::fold_closed_position + cfg::fold_tolerance)
        return false;
    const auto output_angle = [](float angle, float& result) {
        const float x = cfg::fold_input_length * std::cos(angle) - cfg::fold_ground_length;
        const float y = cfg::fold_input_length * std::sin(angle);
        const float length = std::hypot(x, y);
        if (!(length > 0.0f)) return false;
        const float c = cfg::fold_output_length;
        const float b = cfg::fold_coupler_length;
        const float cosine = (c * c + length * length - b * b) / (2.0f * c * length);
        if (!std::isfinite(cosine) || std::abs(cosine) > 1.00001f) return false;
        result = std::atan2(y, x) - std::acos(std::clamp(cosine, -1.0f, 1.0f));
        return true;
    };
    float zero = 0.0f;
    float current = 0.0f;
    const float position = std::clamp(encoder, cfg::fold_open_position, cfg::fold_closed_position);
    if (!output_angle(cfg::fold_input_zero_angle, zero) ||
        !output_angle(cfg::fold_input_zero_angle + position, current)) return false;
    target = cfg::pitch_closed_level_position + std::remainder(current - zero, math::two_pi);
    return std::isfinite(target) && target >= cfg::pitch_manual_motor_min &&
        target <= cfg::pitch_closed_level_position + cfg::fold_tolerance;
}
}

gimbal_control::gimbal_control(gimbal::axis_control& yaw, gimbal::axis_control& pitch,
    const cfg::control_params& config)
    : gimbal_(yaw, pitch, config.gimbal), fold_(config.gimbal.fold_mit), pitch_hold_({cfg::pitch_hold_mit.kp, cfg::pitch_hold_mit.kd}),
      pitch_manual_pid_(cfg::pitch_manual_axis), shooter_(config.shooter), config_(config)
{
}

gimbal_output gimbal_control::update(const gimbal_input& input)
{
    const float manual_max_velocity = cfg::pitch_max_velocity;
    if (std::isfinite(manual_max_velocity) && manual_max_velocity >= 0.0f && manual_max_velocity <= 10.0f)
    {
        pitch_manual_max_velocity_ = manual_max_velocity;
        pitch_manual_pid_.set_max_velocity(manual_max_velocity);
    }
    // Bounded live tuning; rejected writes leave the accepted controller values intact.
    const float pitch_kp = cfg::pitch_hold_mit.kp;
    const float pitch_kd = cfg::pitch_hold_mit.kd;
    const float fold_kp = cfg::fold_mit.kp;
    const float fold_kd = cfg::fold_mit.kd;
    if (pitch_kp >= 0.0f && pitch_kp <= 100.0f && pitch_kd >= 0.05f && pitch_kd <= 5.0f)
        pitch_hold_.tune(pitch_kp, pitch_kd);
    if (fold_kp >= 0.0f && fold_kp <= 100.0f && fold_kd >= 0.05f && fold_kd <= 5.0f)
        fold_.tune(fold_kp, fold_kd);
    const float level_speed = cfg::pitch_level_max_speed;
    const float fold_speed = cfg::fold_max_speed;
    const float lead = cfg::pitch_level_max_lead;
    if (level_speed >= 0.0f && level_speed <= 10.0f) pitch_level_speed_ = level_speed;
    if (fold_speed >= 0.0f && fold_speed <= 10.0f) fold_speed_ = fold_speed;
    if (lead >= 0.0f && lead <= 0.1f) pitch_max_lead_ = lead;
    const bool sample_valid = std::isfinite(input.dt_s) && input.dt_s > 0.0f &&
                              input.dt_s <= config_.max_dt_s &&
                              input.now_ms - input.received_ms <= config_.feedback_timeout_ms;
    // Cached values survive a stopped producer; timestamps prevent stale actuation.
    // A missed deadline also discards integrated targets and pending shots.
    if (!input.remote.armed || !sample_valid ||
        input.now_ms - input.remote.received_ms > config_.command_timeout_ms)//TODO: remote不超时
    {
        // Cooling continues while disarmed, but stale feedback or an invalid dt cannot grant heat.
        if (sample_valid)
        {
            shooter_.update({}, input.shooter, {}, input.dt_s);
        }
        reset(input);
        return {};
    }

    if (!active_ || session_ != input.remote.session)
    {
        // A new arm session must not replay mouse movement or shots from the previous one.
        reset(input);
        active_ = true;
    }

    auto command = input.remote.gimbal;
    command.yaw_delta = input.remote.mouse_yaw - mouse_yaw_;//现在-过去
    command.pitch_delta = input.remote.mouse_pitch - mouse_pitch_;
    mouse_yaw_ = input.remote.mouse_yaw;
    mouse_pitch_ = input.remote.mouse_pitch;
    auto fire = input.remote.shooter;
    
    if (!fire.aim_required && !fire.continuous)
    {
        // Coalesce delayed gestures to one event; never queue a catch-up burst after a stall.
        fire.fire = input.remote.shots != shots_;
    }
    shots_ = input.remote.shots;
    if (command.mode == gimbal::mode::turn)
    {
        // Cancel feeding while turning, but retain friction speed and consume shot events.
        fire.fire = false;
        fire.continuous = true;
        fire.reverse = false;
    }

    const bool fold_online = input.gimbal.fold.state == motor::state::online &&
                             std::isfinite(input.gimbal.fold.fdb.position) &&
                             std::isfinite(input.gimbal.fold.fdb.velocity);
    const bool pitch_online = input.gimbal.pitch.state == motor::state::online &&
                              std::isfinite(input.gimbal.pitch.fdb.position);
    if (!fold_online)
    {
        fold_sample_valid_ = false;
        fold_moving_ = false;
    }
    else
    {
        const float measured = input.gimbal.fold.fdb.position;
        if (!fold_sample_valid_)
        {
            // Recover the physical endpoint and establish a fresh Fn1 toggle baseline.
            fold_position_ = measured;
            fold_previous_ = measured;
            fold_reference_ = measured;
            fold_sample_valid_ = true;
            fold_open_ = std::abs(measured - cfg::fold_open_position) <= cfg::fold_tolerance &&
                std::abs(input.gimbal.fold.fdb.velocity) <= cfg::pitch_refold_settle_speed;
            fold_request_offset_ = fold_open_ != command.fold_requested;
        }
        else
        {
            fold_position_ += std::remainder(measured - fold_previous_, math::two_pi);
            fold_previous_ = measured;
        }
    }

    const bool want_open = command.fold_requested != fold_request_offset_;
    // Measured direction: increasing motor position decreases IMU roll.
    const bool level_ready = input.attitude.online &&
        input.attitude.stage == imu::attitude::phase::running &&
        input.now_ms - input.attitude.received_ms <= config_.gimbal.attitude_timeout_ms &&
        std::isfinite(input.attitude.roll);
    float linkage_target = 0.0f;
    const bool linkage_ready = fold_online && fold_pitch_target(fold_position_, linkage_target);
    // Before refolding, return the manually tilted Pitch joint to the linkage pose.
    const bool recentering = !want_open && fold_open_ && !fold_moving_;
    const bool recentered = pitch_online && linkage_ready &&
        std::abs(input.gimbal.pitch.fdb.position - linkage_target) <= cfg::pitch_refold_tolerance &&
        std::abs(input.gimbal.pitch.fdb.velocity) <= cfg::pitch_refold_settle_speed;
    // Fold and Pitch use encoder geometry throughout folding and unfolding.
    if (fold_online && pitch_online && linkage_ready && (!recentering || recentered) &&
        (want_open != fold_open_ || fold_moving_))
    {
        fold_moving_ = true;
        const float target = want_open ? cfg::fold_open_position : cfg::fold_closed_position;
        const float step = fold_speed_ * input.dt_s;
        fold_reference_ += std::clamp(target - fold_reference_, -step, step);
        if (std::abs(fold_position_ - target) <= cfg::fold_tolerance &&
            std::abs(input.gimbal.fold.fdb.velocity) <= fold_speed_)
        {
            fold_reference_ = target;
            fold_open_ = want_open;
            fold_moving_ = false;
        }
    }

    const auto gimbal = gimbal_.update(command, input.attitude, input.vision, input.gimbal,
        input.now_ms, input.dt_s);

    gimbal_output output{};
    output.gimbal = gimbal.command;
    const bool pitch_released = cfg::pitch_manual_control_enabled &&
                                fold_online && pitch_online && fold_open_ &&
                                !fold_moving_ && want_open;
    // Seed the manual attitude target from the measured pose on every handover.
    if (pitch_released && level_ready)
    {
        if (!pitch_manual_active_)
        {
            pitch_manual_roll_target_ = std::clamp(input.attitude.roll,
                cfg::pitch_manual_roll_min, cfg::pitch_manual_roll_max);
        }
        pitch_manual_roll_target_ = std::clamp(
            pitch_manual_roll_target_ + std::clamp(command.pitch_rate, -pitch_manual_max_velocity_, pitch_manual_max_velocity_) * input.dt_s,
            cfg::pitch_manual_roll_min, cfg::pitch_manual_roll_max);
        pitch_manual_active_ = true;
    }
    else
    {
        pitch_manual_active_ = false;
    }
    output.pitch_target_roll = pitch_released ? pitch_manual_roll_target_ : cfg::pitch_level_roll;
    output.gimbal.pitch = {};
    if (pitch_online)
    {
        const float measured = input.gimbal.pitch.fdb.position;
        if (!pitch_level_active_)
        {
            pitch_level_reference_ = measured;
            pitch_level_active_ = true;
        }
        if (!pitch_released && linkage_ready)
        {
            const float step = (recentering ? cfg::pitch_refold_speed : pitch_level_speed_) * input.dt_s;
            pitch_level_reference_ += std::clamp(
                linkage_target - pitch_level_reference_, -step, step);
        }
        // Keep the same MIT inner controller across fold/manual transitions.
        float gravity_target = 0.0f;
        const float gravity_cos = cfg::pitch_gravity_cos;
        const float gravity_sin = cfg::pitch_gravity_sin;
        if (pitch_released && level_ready && std::isfinite(gravity_cos) &&
            std::isfinite(gravity_sin) && std::abs(gravity_cos) <= 2.0f &&
            std::abs(gravity_sin) <= 2.0f)
        {
            gravity_target = std::clamp(
                gravity_cos * std::cos(input.attitude.roll) +
                gravity_sin * std::sin(input.attitude.roll),
                -cfg::pitch_gravity_limit, cfg::pitch_gravity_limit);
        }
        const float torque_step = cfg::pitch_gravity_slew * input.dt_s;
        pitch_gravity_torque_ += std::clamp(
            gravity_target - pitch_gravity_torque_, -torque_step, torque_step);
        gimbal::axis_ref reference{};
        reference.pos = pitch_level_reference_;
        reference.torque_ff = pitch_gravity_torque_;
        output.gimbal.pitch = pitch_hold_.update(reference, {}, input.dt_s);
    }
    else
    {
        pitch_level_active_ = false;
        pitch_manual_active_ = false;
        pitch_gravity_torque_ = 0.0f;
    }
    if (pitch_released && level_ready)
    {
        const float roll = input.attitude.roll;
        const float pitch = input.attitude.pitch;
        const auto& gyro = input.attitude.gyro;
        const bool rate_valid = std::isfinite(pitch) && std::abs(pitch) < 1.4f &&
            std::isfinite(gyro.x) && std::isfinite(gyro.y) && std::isfinite(gyro.z);
        if (rate_valid)
        {
            const float rate = gyro.x + std::tan(pitch) *
                (std::sin(roll) * gyro.y + std::cos(roll) * gyro.z);
            const cfg::pid_params position{cfg::pitch_position_pid.kp, cfg::pitch_position_pid.ki,
                cfg::pitch_position_pid.kd, cfg::pitch_position_pid.max_iout};
            const cfg::pid_params velocity{cfg::pitch_velocity_pid.kp, cfg::pitch_velocity_pid.ki,
                cfg::pitch_velocity_pid.kd, cfg::pitch_velocity_pid.max_iout};
            const auto gains_valid = [](const cfg::pid_params& gains) {
                return gains.kp >= 0.0f && gains.kp <= 20.0f &&
                    gains.ki >= 0.0f && gains.ki <= 10.0f &&
                    gains.kd >= 0.0f && gains.kd <= 2.0f &&
                    gains.max_iout >= 0.0f && gains.max_iout <= 2.0f;
            };
            if (gains_valid(position) && gains_valid(velocity))
                pitch_manual_pid_.set_pid_params(position, velocity);
            const gimbal::axis_feedback feedback{
                {roll, rate}, {input.gimbal.pitch.fdb.position, input.gimbal.pitch.fdb.velocity}};
            if (!pitch_pid_active_)
            {
                pitch_manual_pid_.reset(feedback);
                // Carry static holding effort into the speed integrator at handover.
                pitch_manual_pid_.seed_torque(input.gimbal.pitch.fdb.torque - pitch_gravity_torque_);
                pitch_pid_active_ = true;
            }
            gimbal::axis_ref reference{};
            reference.pos = pitch_manual_roll_target_;
            reference.min_pos = cfg::pitch_manual_roll_min;
            reference.max_pos = cfg::pitch_manual_roll_max;
            auto effort = pitch_manual_pid_.update(reference, feedback, input.dt_s);
            output.pitch_pid_active = true;
            output.pitch_target_velocity = pitch_manual_pid_.target_velocity();
            output.pitch_actual_velocity = rate;
            effort.cmd.torque = std::clamp(effort.cmd.torque + pitch_gravity_torque_,
                -cfg::pitch_manual_axis.max_cmd, cfg::pitch_manual_axis.max_cmd);
            output.gimbal.pitch = effort;
            // Seed the MIT position reference from the live joint before refolding.
            pitch_level_reference_ = input.gimbal.pitch.fdb.position;
        }
        else
        {
            pitch_pid_active_ = false;
        }
    }
    else
    {
        pitch_pid_active_ = false;
    }
    if (fold_online && pitch_online)
    {
        output.gimbal.fold = fold_.update(
            {fold_reference_, 0.0f, 0.0f},
            {{}, {fold_position_, input.gimbal.fold.fdb.velocity}}, input.dt_s);
    }
    if (input.fold_target && fold_online)
    {
        output.gimbal.fold = fold_.update(*input.fold_target,
            {{}, {input.gimbal.fold.fdb.position, input.gimbal.fold.fdb.velocity}}, input.dt_s);
    }
    output.aim = gimbal.state;
    output.shooter = shooter_.update(fire, input.shooter, gimbal.state, input.dt_s);
    output.fold_requested = want_open;
    return output;
}

void gimbal_control::reset(const gimbal_input& input)
{
    gimbal_.reset(input.attitude, input.gimbal);
    shooter_.reset(input.shooter);
    session_ = input.remote.session;
    shots_ = input.remote.shots;
    mouse_yaw_ = input.remote.mouse_yaw;
    mouse_pitch_ = input.remote.mouse_pitch;
    active_ = false;
    fold_sample_valid_ = false;
    fold_moving_ = false;
    pitch_level_active_ = false;
    pitch_manual_active_ = false;
    pitch_gravity_torque_ = 0.0f;
    pitch_pid_active_ = false;
}

chassis_control::chassis_control(const cfg::control_params& config)
    : chassis_(config.chassis), config_(config)
{
}

chassis::output chassis_control::update(const chassis_input& input)
{
    // The yaw encoder is needed for both follow and view-frame translation.
    if (!input.remote.armed || !std::isfinite(input.dt_s) || input.dt_s <= 0.0f ||
        input.dt_s > config_.max_dt_s ||
        input.now_ms - input.remote.received_ms > config_.command_timeout_ms ||
        input.now_ms - input.received_ms > config_.feedback_timeout_ms ||
        input.yaw.state != motor::state::online ||
        input.now_ms - input.yaw_received_ms > config_.feedback_timeout_ms)
    {
        return {};
    }
    const auto& request = input.remote.chassis;
    const auto& config = config_.chassis;
    const float theta = std::remainder(
        config.yaw_direction * (input.yaw.fdb.position - config.yaw_front), math::two_pi);
    const float cos_yaw = std::cos(theta);
    const float sin_yaw = std::sin(theta);

    chassis::command command{};
    command.enabled = request.enabled;
    command.vx = cos_yaw * request.vx - sin_yaw * request.vy;
    command.vy = sin_yaw * request.vx + cos_yaw * request.vy;
    command.wz = request.wz;
    if (request.mode == chassis::mode::follow)
    {
        const float zero = request.head == chassis::head::front ? config.yaw_front : config.yaw_rear;
        const float error = std::remainder(
            config.yaw_direction * (input.yaw.fdb.position - zero), math::two_pi);
        // Positive error means the gimbal is left of the selected head: turn the chassis left.
        command.wz =
            std::clamp(config.follow_kp * error, -config.follow_max_wz, config.follow_max_wz);
    }
    return chassis_.update(command, input.chassis);
}
} // namespace robot
