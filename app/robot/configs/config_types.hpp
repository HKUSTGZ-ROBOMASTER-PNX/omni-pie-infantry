#pragma once

#include "motor.hpp"
#include "constants.hpp"

#include <cstdint>

namespace robot::cfg
{
struct pid_params
{
    float kp;
    float ki;
    float kd;
    float max_iout;
};

struct ff_params
{
    float lead_time_s;
    float inertia;
    float damping;
    float gravity_gain;
    float cmd_per_torque;
    float coulomb_friction = 0.0f;          // N m, before cmd_per_torque scaling
    float friction_smoothing_speed = 0.15f; // rad/s; positive when friction is enabled
};

struct shooter_params
{
    // Zero fric_speed disables the shooter; zero trigger_speed allows friction-only operation.
    float fric_speed = 0.0f; // rad/s, left positive and right negative
    float fric_ready_ratio = 0.95f;
    float trigger_speed = 0.0f; // Signed forward-feed speed, output-shaft rad/s
    float fric_drop = 6.0f;     // rad/s below either wheel's peak during the current feed
    float heat_per_shot = 10.0f;
    float heat_margin = 0.0f;
};

struct chassis_params
{
    float wheel_radius_m = 0.0f;
    float radius_m = 0.0f;                      // chassis centre to wheel contact, square X-drive
    float max_wheel_speed = 0.0f;               // rad/s, zero disables output
    float wheel_dir[4]{1.0f, 1.0f, 1.0f, 1.0f}; // lf, lb, rb, rf (counter-clockwise from above)
    // Yaw motor feedback positions when aligned with each physical chassis head, rad.
    float yaw_front = 0.0f;
    float yaw_rear = math::pi;
    float yaw_direction = 1.0f; // +1 or -1: positive relative yaw is counter-clockwise
    float follow_kp = 0.0f;     // (rad/s)/rad
    float follow_max_wz = 0.0f; // rad/s, nonnegative
    float follow_velocity_gain = 1.0f; // scale for measured world yaw rate
    float turn_tolerance = 0.03f;     // rad, continuous world yaw error to the half-turn target
    float turn_rate_tolerance = 0.2f; // rad/s, world yaw must slow down before finishing
};

struct remote_params
{
    float yaw_rate = 0.0f; // rad/s at full stick
    float pitch_rate = 0.0f;
    float mouse_yaw = 0.0f; // signed radians per mouse count
    float mouse_pitch = 0.0f;
    float vx = 0.0f; // m/s
    float vy = 0.0f;
    float wz = 0.0f;             // rad/s
    float keyboard_accel = 0.0f; // m/s^2
    float deadband = 0.02f;
    float wheel_trigger = 0.5f;
    float wheel_release = 0.2f;
    uint32_t fn2_hold_ms = 800;
};

struct mit_params
{
    float kp = 0.0f;
    float kd = 0.0f;
};

struct fold_tuning
{
    mit_params mit{};
    mit_params pitch_hold{};
    float speed = 0.0f;       // Fold position slew rate, rad/s
    float pitch_speed = 0.0f; // Pitch MIT position slew rate, rad/s
};

struct four_bar
{
    float ground;     // Pivot centre distances, mm
    float input;
    float coupler;
    float output;
    float input_down; // Input angle relative to the ground link at DOWN, rad
};

struct fold_params
{
    fold_tuning tuning{};
    float up = 0.0f;                // Fold motor angle, rad
    float down = 0.0f;              // rad
    float pitch_zero = 0.0f;        // Pitch encoder angle at the UP end of travel, rad
    float pitch_down = 0.0f;        // Pitch encoder angle at DOWN, rad
    float tolerance = 0.0f;         // rad
    float speed_tolerance = 0.0f;   // rad/s
    float release_tolerance = 0.0f; // rad, wider than the arrival window
    four_bar linkage{};
};

struct gimbal_params
{
    fold_params fold{};
    uint32_t attitude_timeout_ms = 30;
    uint32_t vision_timeout_ms = 100;
    float yaw_rate_limit = 0.0f; // rad/s; positive limits are required to enable control
    float pitch_rate_limit = 0.0f;
    float pitch_motor_min = 0.0f; // mechanical soft stops in encoder radians
    float pitch_motor_max = 0.0f;
    float pitch_direction = 1.0f; // motor displacement per radian of increasing IMU roll
    float acquire_angle = 1.5707963f; // rad, wrapped yaw acquisition window
    float aim_tolerance = 0.02f;      // rad
    float yaw_vision_ff_velocity_weight = 1.0f;
    float yaw_vision_ff_acceleration_weight = 1.0f;
};

struct axis_params
{
    // Continuous-time gains; pid_axis scales ki/kd for each update's dt_s.
    pid_params pos{};
    pid_params vel{};
    ff_params ff{};
    motor::mode mode = motor::mode::relax; // relax disables the axis; otherwise current or torque
    float max_speed = 0.0f;                // rad/s
    float max_cmd = 0.0f;                  // raw current command or Nm, according to mode
    float direction = 1.0f;
};

struct control_params
{
    remote_params remote{};
    gimbal_params gimbal{};
    shooter_params shooter{};
    chassis_params chassis{};
    float max_dt_s = 0.02f;
    uint32_t command_timeout_ms = 100;
    uint32_t feedback_timeout_ms = UINT32_MAX; // Motor snapshots only; referee owns its timeout.
};

struct thread_params
{
    uint32_t stack_bytes;
    uint32_t priority;
    uint32_t period_ticks;
};
} // namespace robot::cfg
