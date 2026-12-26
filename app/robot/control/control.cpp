#include "control.hpp"
#include "configs/robot_config.hpp"
#include "constants.hpp"

#include <algorithm>
#include <cmath>

namespace robot
{
gimbal_control::gimbal_control(gimbal::axis_control& yaw, gimbal::axis_control& pitch,
    const cfg::control_params& config)
    : gimbal_(yaw, pitch, config.gimbal), fold_(config.gimbal.fold_mit), pitch_hold_({cfg::pitch_hold_mit.kp, cfg::pitch_hold_mit.kd}),
      shooter_(config.shooter), config_(config)
{
}

gimbal_output gimbal_control::update(const gimbal_input& input)
{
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
    if (level_speed >= 0.0f && level_speed <= 2.0f) pitch_level_speed_ = level_speed;
    if (fold_speed >= 0.0f && fold_speed <= 2.0f) fold_speed_ = fold_speed;
    if (lead >= 0.0f && lead <= 0.1f) pitch_max_lead_ = lead;
    const float attitude_gain = cfg::pitch_level_kp;
    if (std::isfinite(attitude_gain) && attitude_gain >= 0.0f && attitude_gain <= 20.0f)
    {
        pitch_attitude_gain_ = attitude_gain;
    }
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
            // The closed zero is the only safe origin after disarm or feedback loss.
            fold_position_ = measured;
            fold_previous_ = measured;
            fold_reference_ = measured;
            fold_sample_valid_ = true;
            fold_open_ = false;
        }
        else
        {
            fold_position_ += std::remainder(measured - fold_previous_, math::two_pi);
            fold_previous_ = measured;
        }
    }

    const bool want_open = command.fold_requested;
    // Measured direction: increasing motor position decreases IMU roll.
    const bool level_ready = input.attitude.online &&
        input.attitude.stage == imu::attitude::phase::running &&
        input.now_ms - input.attitude.received_ms <= config_.gimbal.attitude_timeout_ms &&
        std::isfinite(input.attitude.roll);
    // Advance Fold only while Pitch tracks the level compensation target.
    if (fold_online && pitch_online && level_ready && (want_open != fold_open_ || fold_moving_))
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
            pitch_manual_roll_target_ + std::clamp(command.pitch_rate, -cfg::remote.pitch_rate, cfg::remote.pitch_rate) * input.dt_s,
            cfg::pitch_manual_roll_min, cfg::pitch_manual_roll_max);
        pitch_manual_active_ = true;
    }
    else
    {
        pitch_manual_active_ = false;
    }
    output.gimbal.pitch = {};
    if (pitch_online)
    {
        const float measured = input.gimbal.pitch.fdb.position;
        if (!pitch_level_active_)
        {
            pitch_level_reference_ = measured;
            pitch_level_active_ = true;
        }
        const bool folded = fold_online && !want_open && !fold_moving_ &&
            std::abs(fold_position_ - cfg::fold_closed_position) <= cfg::fold_tolerance;
        if (folded)
        {
            // Hold the calibrated joint pose relative to the chassis on a slope.
            const float step = pitch_level_speed_ * input.dt_s;
            pitch_level_reference_ += std::clamp(
                cfg::pitch_closed_level_position - pitch_level_reference_, -step, step);
        }
        else if (level_ready)
        {
            const float target = pitch_released ? pitch_manual_roll_target_ : cfg::pitch_level_roll;
            const float max_speed = pitch_released ? cfg::remote.pitch_rate : pitch_level_speed_;
            const float speed = std::clamp(pitch_attitude_gain_ * (input.attitude.roll - target),
                -max_speed, max_speed);
            float reference = std::clamp(pitch_level_reference_ + speed * input.dt_s,
                measured - pitch_max_lead_, measured + pitch_max_lead_);
            const float minimum = pitch_released ? cfg::pitch_manual_motor_min :
                std::min(cfg::pitch_manual_motor_min, cfg::pitch_level_position);
            const float maximum = pitch_released ? cfg::pitch_manual_motor_max :
                std::max(cfg::pitch_manual_motor_max, cfg::pitch_closed_level_position);
            // At a measured stop, freeze the target instead of commanding a jump inward.
            if ((reference < minimum && reference < measured) ||
                (reference > maximum && reference > measured))
            {
                reference = measured;
            }
            pitch_level_reference_ = reference;
        }
        // Keep the same MIT inner controller across fold/manual transitions.
        output.gimbal.pitch = pitch_hold_.update(
            {pitch_level_reference_, 0.0f, 0.0f}, {}, input.dt_s);
    }
    else
    {
        pitch_level_active_ = false;
        pitch_manual_active_ = false;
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
    output.fold_requested = command.fold_requested;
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
