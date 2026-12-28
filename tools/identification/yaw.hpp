#pragma once

#include "excitation.hpp"

namespace identification
{
class yaw_experiment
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
        wave::sample reference; // encoder position and derivatives
        bool reset_pid;
    };

    explicit yaw_experiment(const yaw_config& config = yaw_settings) : config_(config)
    {
    }

    void cancel()
    {
        if (state_ != phase::idle)
        {
            state_ = phase::holding;
            capture_hold_ = true;
        }
    }

    // Caller supplies finite encoder samples, calibrated head and a valid control-period dt.
    output update(bool request, float position, float speed, float head, float dt)
    {
        const auto previous = state_;
        if (request && !requested_)
        {
            // HINT: Validate experiment parameters before taking ownership of the yaw reference.
            const bool valid =
                excitation::valid(config_.signal) && std::isfinite(config_.center_tolerance) &&
                config_.center_tolerance > 0.0f && std::isfinite(config_.settle_speed) &&
                config_.settle_speed >= 0.0f && std::isfinite(config_.settle_time) &&
                config_.settle_time > 0.0f && std::isfinite(config_.center_timeout) &&
                config_.center_timeout > config_.settle_time;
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
        wave::sample reference{hold_, 0.0f, 0.0f};
        if (state_ == phase::centering)
        {
            reference.position = head;
            elapsed_ += dt;
            const float error = std::remainder(position - head, math::two_pi);
            settled_ = std::abs(error) <= config_.center_tolerance &&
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
            if (elapsed_ >= config_.signal.duration)
            {
                cancel();
            }
            else
            {
                reference = signal_.sample(elapsed_);
                reference.position += head;
                elapsed_ += dt;
            }
        }
        if (capture_hold_)
        {
            hold_ = position;
            capture_hold_ = false;
        }
        if (state_ == phase::holding)
        {
            reference = {hold_, 0.0f, 0.0f};
        }
        return {state_, reference, state_ != previous};
    }

private:
    yaw_config config_;
    excitation signal_;
    phase state_ = phase::idle;
    bool requested_ = false;
    bool capture_hold_ = false;
    float hold_ = 0.0f;
    float settled_ = 0.0f;
    double elapsed_ = 0.0;
};
} // namespace identification
