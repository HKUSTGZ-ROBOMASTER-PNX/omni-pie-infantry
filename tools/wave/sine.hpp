#pragma once

#include <cmath>

namespace wave
{
struct sample
{
    float position;
    float velocity;
    float acceleration;
};

// Phase is in radians, frequency in Hz, amplitude in rad.
inline sample sine(float phase, float frequency = 1.0f, float amplitude = 0.07f)
{
    constexpr float two_pi = 6.283185307179586f;
    const float omega = two_pi * frequency;
    const float position = amplitude * std::sin(phase);
    return {position, amplitude * omega * std::cos(phase), -omega * omega * position};
}
} // namespace wave
