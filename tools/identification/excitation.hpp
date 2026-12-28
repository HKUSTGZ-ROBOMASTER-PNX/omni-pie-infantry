#pragma once

#include "config.hpp"
#include "constants.hpp"
#include "../wave/sine.hpp"

#include <algorithm>
#include <cmath>

namespace identification
{
// One generator per experiment. No timers, threads, allocation or communication.
class excitation
{
public:
    void start(const signal_config& config)
    {
        config_ = config;
        random_ = config.seed;
        next_step_ = 0.0;
        step_ = 0.0f;
    }

    static bool valid(const signal_config& c)
    {
        if (!std::isfinite(c.duration) || c.duration <= 0.0f)
        {
            return false;
        }
        if (c.type == mode::chirp)
        {
            return std::isfinite(c.start_frequency) && c.start_frequency > 0.0f &&
                   std::isfinite(c.end_frequency) && c.end_frequency > 0.0f &&
                   std::isfinite(c.amplitude) && c.amplitude >= 0.0f &&
                   std::isfinite(c.fade_time) && c.fade_time >= 0.0f &&
                   c.fade_time <= c.duration * 0.5f;
        }
        return c.type == mode::random_step && std::isfinite(c.min_amplitude) &&
               std::isfinite(c.max_amplitude) && c.min_amplitude >= 0.0f &&
               c.max_amplitude >= c.min_amplitude && std::isfinite(c.min_hold) &&
               c.min_hold > 0.0f && std::isfinite(c.max_hold) && c.max_hold >= c.min_hold;
    }

    // Reproducible position steps. Call start() once, then supply monotonic elapsed seconds.
    wave::sample random_step(double elapsed)
    {
        if (elapsed < 0.0 || elapsed >= config_.duration)
        {
            return {};
        }
        if (elapsed >= next_step_)
        {
            const float magnitude =
                config_.min_amplitude + uniform() * (config_.max_amplitude - config_.min_amplitude);
            step_ = uniform() < 0.5f ? -magnitude : magnitude;
            next_step_ =
                elapsed + config_.min_hold + uniform() * (config_.max_hold - config_.min_hold);
        }
        // Position steps have no velocity or acceleration feedforward at their discontinuities.
        return {step_, 0.0f, 0.0f};
    }

    // elapsed is monotonically increasing seconds since excitation started.
    wave::sample sample(double elapsed)
    {
        if (config_.type == mode::random_step)
        {
            return random_step(elapsed);
        }
        if (elapsed < 0.0 || elapsed >= config_.duration)
        {
            return {};
        }

        const double rate =
            std::log(double(config_.end_frequency) / config_.start_frequency) / config_.duration;
        const double phase = math::two_pi * config_.start_frequency *
                             (rate == 0.0 ? elapsed : std::expm1(rate * elapsed) / rate);
        const double omega = math::two_pi * config_.start_frequency * std::exp(rate * elapsed);
        double envelope = 1.0;
        double envelope_velocity = 0.0;
        double envelope_acceleration = 0.0;
        if (config_.fade_time > 0.0f)
        {
            const double fade = std::min(elapsed, double(config_.duration) - elapsed);
            if (fade < config_.fade_time)
            {
                envelope = 0.5 * (1.0 - std::cos(math::pi * fade / config_.fade_time));
                const double fade_rate = math::pi / config_.fade_time;
                const double direction = elapsed < config_.fade_time ? 1.0 : -1.0;
                envelope_velocity = direction * 0.5 * fade_rate * std::sin(fade_rate * fade);
                envelope_acceleration = 0.5 * fade_rate * fade_rate * std::cos(fade_rate * fade);
            }
        }
        const double sine = std::sin(phase);
        const double cosine = std::cos(phase);
        return {float(config_.amplitude * envelope * sine),
            float(config_.amplitude * (envelope_velocity * sine + envelope * omega * cosine)),
            float(config_.amplitude *
                  (envelope_acceleration * sine + 2.0 * envelope_velocity * omega * cosine +
                      envelope * rate * omega * cosine - envelope * omega * omega * sine))};
    }

private:
    float uniform()
    {
        // Defined unsigned overflow, independent of the platform's std::rand implementation.
        random_ = random_ * 1664525U + 1013904223U;
        return float(random_ >> 8U) / 16777216.0f;
    }

    signal_config config_{};
    uint32_t random_ = 1U;
    double next_step_ = 0.0;
    float step_ = 0.0f;
};
} // namespace identification
