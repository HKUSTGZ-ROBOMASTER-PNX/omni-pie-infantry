#include "control.hpp"

#include <algorithm>
#include <cmath>

namespace robot::shooter
{
controller::controller(const cfg::shooter_params& config) : config_(config)
{
}

output controller::update(const command& command, const feedback& feedback,
    const gimbal::status& aim, float dt_s)
{
    output output{};
    // gimbal_control owns dt validation. Invalid/stale referee data cannot grant heat credit.
    const bool heat_valid = feedback.heat_valid && std::isfinite(feedback.heat) &&
                            feedback.heat >= 0.0f && std::isfinite(feedback.heat_limit) &&
                            feedback.heat_limit > 0.0f && std::isfinite(feedback.cooling_rate) &&
                            feedback.cooling_rate >= 0.0f;
    if (heat_valid)
    {
        if (heat_seen_)
        {
            heat_estimate_ = std::max(0.0f, heat_estimate_ - feedback.cooling_rate * dt_s);
        }
        if (!heat_seen_ || heat_sequence_ != feedback.heat_sequence)
        {
            // Never erase reservations merely because a delayed heat packet arrived.
            heat_estimate_ = std::max(heat_estimate_, feedback.heat);
            heat_sequence_ = feedback.heat_sequence;
            heat_seen_ = true;
        }
    }

    const bool motors_valid = feedback.fric_left.state == motor::state::online &&
                              feedback.fric_right.state == motor::state::online &&
                              feedback.trigger.state == motor::state::online &&
                              std::isfinite(feedback.fric_left.fdb.velocity) &&
                              std::isfinite(feedback.fric_right.fdb.velocity);
    // Offline or invalid wheel feedback cannot be interpreted as a projectile's speed drop.
    if (!command.enabled || config_.fric_speed == 0.0f || !motors_valid)
    {
        active_ = false;
        return output;
    }

    output.fric_left.mode = motor::mode::vel;
    output.fric_left.cmd.velocity = config_.fric_speed;
    output.fric_right.mode = motor::mode::vel;
    output.fric_right.cmd.velocity = -config_.fric_speed;
    output.trigger.mode = motor::mode::vel;

    // Switching fire modes must cancel the previous mode's unfinished feeding motion.
    if (active_ && (continuous_ != command.continuous || aim_required_ != command.aim_required))
    {
        active_ = false;
    }

    if (command.reverse)
    {
        active_ = false;
        // Reverse and fire together are contradictory; never select an arbitrary direction.
        if (!command.fire)
        {
            output.trigger.cmd.velocity = -config_.trigger_speed;
        }
        return output;
    }

    if (!heat_valid || heat_estimate_ + config_.heat_margin > feedback.heat_limit ||
        (command.continuous && !command.fire))
    {
        active_ = false;
        return output;
    }

    if (active_)
    {
        const float left_speed = std::abs(feedback.fric_left.fdb.velocity);
        const float right_speed = std::abs(feedback.fric_right.fdb.velocity);
        fric_left_peak_ = std::max(fric_left_peak_, left_speed);
        fric_right_peak_ = std::max(fric_right_peak_, right_speed);
        if (fric_left_peak_ - left_speed >= config_.fric_drop ||
            fric_right_peak_ - right_speed >= config_.fric_drop)
        {
            active_ = false;
            // Emit zero feed for this tick; a held request may start again on the next tick.
            return output;
        }

        // Aim permission only starts a shot. Finish this feed on the wheel speed drop.
        output.trigger.cmd.velocity = config_.trigger_speed;
        return output;
    }

    const float ready_speed = config_.fric_speed * config_.fric_ready_ratio;
    const bool ready = feedback.fric_left.fdb.velocity >= ready_speed &&
                       feedback.fric_right.fdb.velocity <= -ready_speed;
    const bool aimed = !command.aim_required || !aim.vision_available ||
                       (aim.ready && aim.aimed && aim.fire_allowed);
    if (command.fire && ready && aimed && config_.trigger_speed != 0.0f &&
        heat_estimate_ + config_.heat_per_shot + config_.heat_margin <= feedback.heat_limit)
    {
        active_ = true;
        continuous_ = command.continuous;
        aim_required_ = command.aim_required;
        fric_left_peak_ = std::abs(feedback.fric_left.fdb.velocity);
        fric_right_peak_ = std::abs(feedback.fric_right.fdb.velocity);
        // Reserve on start: cancellation cannot prove that no projectile was fed.
        heat_estimate_ += config_.heat_per_shot;
        output.trigger.cmd.velocity = config_.trigger_speed;
    }
    return output;
}

void controller::reset(const feedback& feedback)
{
    active_ = false;
    fric_left_peak_ = 0.0f;
    fric_right_peak_ = 0.0f;
    if (feedback.heat_valid && std::isfinite(feedback.heat) && feedback.heat >= 0.0f &&
        (!heat_seen_ || heat_sequence_ != feedback.heat_sequence))
    {
        // Disarming must not reclaim heat reserved for an unconfirmed shot.
        heat_estimate_ = std::max(heat_estimate_, feedback.heat);
        heat_sequence_ = feedback.heat_sequence;
        heat_seen_ = true;
    }
}
} // namespace robot::shooter
