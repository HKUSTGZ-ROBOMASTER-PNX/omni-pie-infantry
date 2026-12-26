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

inline constexpr float dm_position_limit = math::two_pi;
inline constexpr float dm_velocity_limit = 15.0f;
inline constexpr float dm_torque_limit = 10.0f;
inline constexpr std::uint32_t fold_tx_period_us = 4000;//us, 250 Hz, for fold motor

// DJI speed-loop gains are discrete values tuned for the 1 ms motor tasks.
inline constexpr pid_params fric_speed_pid{100.0f, 0.0f, 0.0f, 3.0f};
inline constexpr pid_params trigger_speed_pid{200.0f, 0.0f, 0.0f, 1000.0f};
inline constexpr pid_params wheel_speed_pid{500.0f, 0.0f, 0.0f, 0.0f};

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

inline constexpr pid_params yaw_pos_pid{0.5f, 0.0f, 0.0f, 0.0f};
inline constexpr pid_params yaw_spd_pid{0.5f, 0.0f, 0.0f, 0.0f};
inline constexpr ff_params yaw_ff{0.02f, 0.0001f, 0.0001f, 0, 0.0001f};
inline constexpr float yaw_cmd_limit = 100.0f;

inline constexpr chassis_params chassis{
    0.075f,                    // wheel_radius_m
    0.281532f,                      // radius_m
    40.0f,                     // max_wheel_speed, output-shaft rad/s
    {1.0f, 1.0f, 1.0f, 1.0f},  // wheel_dir: lf, lb, rb, rf
    0.0f,                      // yaw_front: replace with measured motor position, rad
    math::pi,                  // yaw_rear: replace with measured motor position, rad
    1.0f,                      // yaw_direction: +1 or -1
    0.0f,                      // follow_kp: fill after confirming yaw_direction
    0.0f,                      // follow_max_wz: rad/s
    0.03f,                     // turn_tolerance: rad
    0.2f,                      // turn_rate_tolerance: rad/s
};

// Fill measured limits and tuned gains before enabling actuator output.
inline volatile float pitch_max_velocity = 4.0f; // rad/s, shared stick and PID speed limit
inline constexpr remote_params remote = [] {
    remote_params value{};
    value.vx = 2.0f; // m/s, before wheel-speed saturation
    value.vy = 2.0f; // m/s, before wheel-speed saturation
    value.pitch_rate = 2.0f; // right stick Y, maximum commanded attitude rate, rad/s
    return value;
}();
inline constexpr float pitch_manual_roll_min = -0.4657744f;
inline constexpr float pitch_manual_roll_max = 0.7651519f;
inline constexpr float pitch_manual_motor_min = -0.7809043f;
inline constexpr float pitch_manual_motor_max = 0.4428477f;
// Fold travels from its calibrated zero toward negative position feedback.
inline constexpr float fold_open_position = -1.977f; // rad, measured at the unfolded stop after zeroing
inline constexpr float fold_closed_position = 0.0f;
// Four-bar centre distances, mm; fitted assembly branch from three level poses.
inline constexpr float fold_ground_length = 59.690f;
inline constexpr float fold_input_length = 62.0f;
inline constexpr float fold_coupler_length = 44.28f;
inline constexpr float fold_output_length = 101.882f;
inline constexpr float fold_input_zero_angle = 3.116428207f; // relative to OD, rad
inline constexpr float pitch_level_position = 0.0f; // level at full extension
inline constexpr float pitch_closed_level_position = 0.97304f; // measured level pose when folded
inline constexpr float pitch_level_roll = 0.008f; // rad, measured horizontal attitude
inline volatile float pitch_level_max_speed = 7.0f; // rad/s
inline volatile float pitch_level_max_lead = 0.05f; // rad, maximum reference tracking error
inline volatile float fold_max_speed = 5.0f; // rad/s, initial commissioning limit
inline constexpr float fold_tolerance = 0.05f;
inline constexpr float pitch_refold_speed = 3.0f; // encoder recenter speed, rad/s
inline constexpr float pitch_refold_tolerance = 0.1f; // rad
inline constexpr float pitch_refold_settle_speed = 0.1f; // rad/s
inline constexpr float pitch_level_tolerance = 0.05f;
inline volatile mit_params fold_mit{20.0f, 1.0f}; // initial MIT gains, tune on hardware
inline volatile mit_params pitch_hold_mit{100.0f, 1.5f};
// Unfolded gravity model, N m. Tune from measured static holding torque.
inline volatile float pitch_gravity_cos = 0.0f; // accepted range [-2, 2]
inline volatile float pitch_gravity_sin = 0.0f; // accepted range [-2, 2]
inline constexpr float pitch_gravity_limit = 1.0f; // feedforward component only, N m
inline constexpr float pitch_gravity_slew = 1.0f; // N m/s
inline constexpr gimbal_params gimbal{{20.0f, 0.5f}}; // runtime gains are applied each cycle
inline constexpr shooter_params shooter{};
inline constexpr axis_params yaw_axis{yaw_pos_pid, yaw_spd_pid, yaw_ff, motor::mode::torque, 0.0f,
    yaw_cmd_limit};
// Enable handover only after the manual Pitch controller is configured and validated.
inline constexpr bool pitch_manual_control_enabled = true;
inline constexpr axis_params pitch_axis{{}, {}, {}, motor::mode::torque};
// Unfolded roll cascade: angle PID -> Euler roll-rate PID -> motor torque.
inline volatile pid_params pitch_position_pid{18.0f, 0.0f, 0.6f, 0.0f};
inline volatile pid_params pitch_velocity_pid{1.0f, 1.0f, 0.0f, 2.0f};
inline const axis_params pitch_manual_axis{
    {pitch_position_pid.kp, pitch_position_pid.ki, pitch_position_pid.kd, pitch_position_pid.max_iout},
    {pitch_velocity_pid.kp, pitch_velocity_pid.ki, pitch_velocity_pid.kd, pitch_velocity_pid.max_iout}, {},
    motor::mode::torque, pitch_max_velocity, 3.0f, -1.0f};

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
// Per USB transfer, in milliseconds. Bound host stalls independently of the control tasks.
inline constexpr uint32_t vision_write_timeout_ms = 20;
} // namespace robot::cfg
