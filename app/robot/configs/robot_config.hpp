#pragma once

#include "config_types.hpp"
#include "bsp_can.hpp"

#include <cstdint>

namespace robot::cfg
{
inline constexpr bsp::can::config shooter_can{
    bsp::can::handle::fdcan1, bsp::can::id_type::standard};
inline constexpr bsp::can::config gimbal_can{
    bsp::can::handle::fdcan2, bsp::can::id_type::standard};
inline constexpr bsp::can::config chassis_can{
    bsp::can::handle::fdcan3,  bsp::can::id_type::standard};

inline constexpr std::uint16_t fric_left_id = 0x201;
inline constexpr std::uint16_t fric_right_id = 0x202;
inline constexpr std::uint16_t trigger_id = 0x203;

inline constexpr std::uint16_t wheel_lf_id = 0x201;
inline constexpr std::uint16_t wheel_lb_id = 0x202;
inline constexpr std::uint16_t wheel_rb_id = 0x203;
inline constexpr std::uint16_t wheel_rf_id = 0x204;

inline constexpr std::uint16_t yaw_control_id = 0x01;
inline constexpr std::uint16_t pitch_control_id = 0x02;
inline constexpr std::uint16_t fold_control_id = 0x03;
inline constexpr std::uint16_t yaw_feedback_id = 0x11;
inline constexpr std::uint16_t pitch_feedback_id = 0x12;
inline constexpr std::uint16_t fold_feedback_id = 0x13;

// Match the drive's P_MAX before calibrating encoder positions.
inline constexpr float dm_position_limit = math::two_pi;
// Provisional Yaw P_MAX: a full turn read as pi with the 2pi scale.
inline constexpr float yaw_position_limit = 2.0f * math::two_pi;
inline constexpr float dm_velocity_limit = 15.0f;
inline constexpr float dm_torque_limit = 10.0f;
inline constexpr std::uint32_t fold_tx_period_us = 4000;//us, 250 Hz, for fold motor

// DJI speed-loop gains are discrete values tuned for the 1 ms motor tasks.
inline constexpr pid_params fric_speed_pid{100.0f, 0.0f, 0.0f, 3.0f};
inline constexpr pid_params trigger_speed_pid{800.0f, 0.0f, 0.0f, 1000.0f};
inline constexpr pid_params wheel_speed_pid{500.0f, 0.2f, 0.0f, 4000.0f};

enum class motor_test_target : std::uint8_t
{
    none,
    fric_left,
    fric_right,
    trigger,
    wheel_lf,
    wheel_lb,
    wheel_rb,
    wheel_rf,
    yaw,
    pitch,
    fold,
};

// Select one motor for direct CAN bring-up. Zero values test enable and feedback without motion.
inline constexpr motor_test_target motor_test = motor_test_target::none;
inline constexpr float motor_test_velocity = 0.0f; // output-shaft rad/s for DJI motors
inline constexpr float motor_test_torque = 0.0f;   // Nm for DM4310

inline constexpr pid_params yaw_pos_pid{48.0f, 0.0f, 1.0f, 0.0f}; // Tune the rate loop first.
inline constexpr pid_params yaw_spd_pid{1.3f, 0.0f, 0.007f, 0.0f};
inline constexpr ff_params yaw_ff{0.01f, 0.18f, 0.10f, 0.0f, 0.8f, 0.30f, 0.15f};
inline constexpr float yaw_cmd_limit = 10.0f; // Nm

inline constexpr chassis_params chassis{
    0.075f,                    // wheel_radius_m
    0.281532f,                      // radius_m
    40.0f,                     // max_wheel_speed, output-shaft rad/s
    {1.0f, 1.0f, 1.0f, 1.0f},  // wheel_dir: lf, lb, rb, rf
    3.0705016,               // yaw_front, rad, mean of two turns at the corrected scale
    -0.12291241f,                // yaw_rear, rad
    -1.0f,                     // yaw_direction: CCW decreases the encoder angle
    6.0f,                      // follow_kp, (rad/s)/rad
    3.0f,                      // follow_max_wz, rad/s
    0.9f,                      // follow_velocity_gain
    0.03f,                     // turn_tolerance: rad
    0.2f,                      // turn_rate_tolerance: rad/s
};

inline constexpr remote_params remote = []
{
    remote_params value{};
    value.vx = 1.5f; // m/s
    value.vy = 1.5f; // m/s
    value.yaw_rate = 2.0f; // rad/s
    value.pitch_rate = 4.0f; // rad/s
    return value;
}();

// dev/infantry calibration. Verify damping with the corrected MIT Kd encoding.
inline constexpr fold_params fold{
    {
        {20.0f, 1.0f},  // Fold MIT kp, kd
        {100.0f, 1.5f}, // Pitch hold MIT kp, kd
        5.0f,           // Fold slew rate, rad/s
        7.0f,           // Pitch MIT slew rate, rad/s
    },
    -1.977f,  // up, rad
    0.0f,     // down, rad
    0.0f,     // pitch_zero, rad
    0.97304f, // pitch_down, rad
    0.03f,    // tolerance, rad
    0.2f,     // speed_tolerance, rad/s
    0.05f,    // release_tolerance, rad
    {59.690f, 62.0f, 44.28f, 101.882f, 3.116428207f}, // Four-bar fit from three level poses
};
inline constexpr gimbal_params gimbal = []
{
    gimbal_params value{fold};
    value.yaw_rate_limit = remote.yaw_rate;
    value.pitch_rate_limit = remote.pitch_rate;
    // HINT: 展开时从实测机械止点向内留出调试余量，单位 rad。
    constexpr float margin = 0.03f;
    value.pitch_motor_min = -0.7809043f + margin;
    value.pitch_motor_max = 0.4428477f - margin;
    value.pitch_direction = -1.0f; // Increasing encoder angle decreases IMU roll.
    value.aim_tolerance = 0.01f; // Match big_head's automatic-fire angle window, rad.
    value.yaw_vision_ff_velocity_weight = 0.8f;
    value.yaw_vision_ff_acceleration_weight = 0.6f;
    return value;
}();
// HINT: 相同的 Fold 端点无法区分 UP 和 DOWN。
static_assert(fold.up != fold.down);
// HINT: 展开时的 Pitch 编码器上下限必须有序。
static_assert(gimbal.pitch_motor_min < gimbal.pitch_motor_max);
inline constexpr shooter_params shooter = []
{
    shooter_params value{};
    value.fric_speed = 700.0f; // rad/s, left positive and right negative，700
    value.trigger_speed = -8.0f; // M2006 output-shaft rad/s; negative feeds on this mechanism
    return value;
}();
// Positive IMU yaw is CCW. Positive motor torque increases encoder position.
inline constexpr axis_params yaw_axis{yaw_pos_pid, yaw_spd_pid, yaw_ff, motor::mode::torque, 2.0f,
    yaw_cmd_limit, -1.0f};
// dev/infantry UP cascade. pid_axis scales Ki and Kd with the actual sample period.
inline constexpr axis_params pitch_axis{
    {43.0f, 0.0f, 0.5f, 0.0f}, {2.0f, 0.0f, 0.0f, 2.0f},
    {0.0f, 0.0f, 0.0f, 2.0f, 1.0f, 0.0f, 0.15f}, motor::mode::torque,
    gimbal.pitch_rate_limit, 9.0f, gimbal.pitch_direction};

inline constexpr control_params control{remote, gimbal, shooter, chassis, 0.02f};
inline constexpr thread_params gimbal_thread{4096, 4, 1};
inline constexpr thread_params chassis_thread{4096, 4, 1};
inline constexpr thread_params input_thread{4096, 3, 1};
inline constexpr thread_params debug_thread{2048, 15, 20};
inline constexpr uint32_t debug_pulse_ticks = 150;
inline constexpr uint32_t debug_code_gap_ticks = 1000;
inline constexpr uint32_t debug_imu_timeout_ms = 100;

inline constexpr uint32_t vt03_baud_rate = 921600;
inline constexpr uint32_t remote_retry_ms = 100; // UART startup/RX error retry, as in big_head.
inline constexpr thread_params vision_thread{2048, 11, 2};
inline constexpr float vision_default_bullet_speed = 23.5f; // m/s, used without a referee measurement.
// Match the legacy stream: UINT32_MAX maps to TX_WAIT_FOREVER at the board's 1000 ticks/s.
inline constexpr uint32_t vision_write_timeout_ms = UINT32_MAX;
} // namespace robot::cfg
