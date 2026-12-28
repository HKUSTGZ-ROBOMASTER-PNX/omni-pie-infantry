#pragma once

#include "excitation.hpp"

namespace identification
{
class pitch_experiment
{
public:
    enum class phase : uint8_t
    {
        idle,
        centering,
        exciting,
        holding,
    };

    struct output
    {
        phase state;
        float hold_position;    // encoder coordinates, normal controller performs position holding
        wave::sample reference; // IMU position offset and its derivatives, only while exciting
        bool reset_pid;
    };

    explicit pitch_experiment(const pitch_config& config = pitch_settings) : config_(config)
    {
    }

    // Faults and Fold transitions terminate a run. A held request cannot restart it.
    void cancel()
    {
        if (state_ != phase::idle)
        {
            state_ = phase::holding;
            capture_hold_ = true;
        }
    }

    // Caller provides finite encoder samples, ordered soft limits and a valid control-period dt.
    output update(bool request, float position, float speed, float minimum, float maximum, float dt)
    {
        const auto previous = state_;
        const float center =0.0f;
        if (request && !requested_)
        {
            // HINT: Validate settings and reference clearance before starting position excitation.
            const float amplitude = config_.signal.type == mode::chirp
                                        ? config_.signal.amplitude
                                        : config_.signal.max_amplitude;
            const bool valid =
                excitation::valid(config_.signal) && std::isfinite(config_.center_tolerance) &&
                config_.center_tolerance > 0.0f && std::isfinite(config_.settle_speed) &&
                config_.settle_speed >= 0.0f && std::isfinite(config_.settle_time) &&
                config_.settle_time > 0.0f && std::isfinite(config_.center_timeout) &&
                config_.center_timeout > config_.settle_time &&
                std::isfinite(config_.limit_margin) && config_.limit_margin > 0.0f &&
                amplitude + config_.limit_margin + config_.center_tolerance <
                    (maximum - minimum) * 0.5f &&
                std::isfinite(config_.reaction_time) && config_.reaction_time >= 0.0f &&
                std::isfinite(config_.braking_acceleration) && config_.braking_acceleration > 0.0f;
            state_ = valid ? phase::centering : phase::holding;
            capture_hold_ = !valid;
            elapsed_ = 0.0;
            settled_ = 0.0f;
            signal_.start(config_.signal);
        }
        if (!request && requested_)
        {
            cancel();
        }
        requested_ = request;
        wave::sample reference{};
        if (state_ == phase::centering)
        {
            hold_ = center;
            elapsed_ += dt;
            settled_ = std::abs(position - center) <= config_.center_tolerance &&
                               std::abs(speed) <= config_.settle_speed
                           ? settled_ + dt
                           : 0.0f;
            if (settled_ >= config_.settle_time)
            {
                state_ = phase::exciting;
                elapsed_ = 0.0;
            }
            else if (elapsed_ >= config_.center_timeout)
            {
                cancel();
            }
        }
        if (state_ == phase::exciting)
        {
            // HINT: Reserve static clearance plus outward reaction travel and braking distance.
            const float lower_speed = std::max(-speed, 0.0f);
            const float upper_speed = std::max(speed, 0.0f);
            const float lower_margin =
                config_.limit_margin + lower_speed * config_.reaction_time +
                lower_speed * lower_speed / (2.0f * config_.braking_acceleration);
            const float upper_margin =
                config_.limit_margin + upper_speed * config_.reaction_time +
                upper_speed * upper_speed / (2.0f * config_.braking_acceleration);
            if (position <= minimum + lower_margin || position >= maximum - upper_margin ||
                elapsed_ >= config_.signal.duration)
            {
                cancel();
            }
            else
            {
                reference = signal_.sample(elapsed_);
                elapsed_ += dt;
            }
        }
        if (capture_hold_)
        {
            // HINT: Resume position control at the measured stopping point inside the soft limits.
            hold_ = std::clamp(position, minimum, maximum);
            capture_hold_ = false;
        }
        return {state_, hold_, reference, state_ != previous};
    }

private:
    pitch_config config_;
    excitation signal_;
    phase state_ = phase::idle;
    bool requested_ = false;
    bool capture_hold_ = false;
    float hold_ = 0.0f;
    float settled_ = 0.0f;
    double elapsed_ = 0.0;
};
} // namespace identification
