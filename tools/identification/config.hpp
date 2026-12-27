#pragma once

#include <cstdint>

namespace identification
{
enum class mode : uint8_t
{
    chirp,
    random_step,
};

struct signal_config
{
    mode type = mode::chirp;
    float duration = 20.0f;       // s
    float start_frequency = 1.0f; // Hz
    float end_frequency = 5.0f;   // Hz
    float amplitude = 0.08f;      // rad, chirp peak
    float fade_time = 1.0f;       // s, at each end of chirp
    float min_amplitude = 0.01f;  // rad, random step magnitude
    float max_amplitude = 0.02f;  // rad
    float min_hold = 0.05f;       // s
    float max_hold = 0.2f;        // s
    uint32_t seed = 1U;
};

struct pitch_config
{
    signal_config signal{};
    float center_tolerance = 0.02f;    // encoder rad
    float settle_speed = 0.05f;        // encoder rad/s
    float settle_time = 0.5f;          // s continuously inside both tolerances
    float center_timeout = 10.0f;      // s
    float limit_margin = 0.08f;        // rad inside the existing soft limits
    float reaction_time = 0.02f;       // s of outward travel before braking
    float braking_acceleration = 2.0f; // rad/s^2, assumed available deceleration
};

// Position offsets are in the existing Pitch IMU control coordinate system.
inline constexpr pitch_config pitch_settings{};
} // namespace identification
