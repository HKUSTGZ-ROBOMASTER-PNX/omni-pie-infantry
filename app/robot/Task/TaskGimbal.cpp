#include "control/control.hpp"
#include "configs/build_config.hpp"
#include "configs/robot_config.hpp"
#include "dji_manager.hpp"
#include "dm4310.hpp"
#include "dm_manager.hpp"
#include "m2006.hpp"
#include "m3508.hpp"
#include "main.h"
#include "tx_api.h"

#if DEBUG_ID_PITCH || DEBUG_YAW_ID
#include <algorithm>
#endif

#if DEBUG_ID_PITCH
volatile float pitch_torque_cmd = 0.0f;
extern volatile float pitch_gyro;
#endif
#if DEBUG_YAW_ID
volatile float yaw_torque_cmd = 0.0f;
extern volatile float yaw_gyro;
#endif

#if ENABLE_ACQUISITION
#include "acquisition.hpp"
#if DEBUG_ID_PITCH || DEBUG_YAW_ID
static_assert(acquisition::channel_count == 2U, "Gimbal acquisition records two channels");
#else
static_assert(acquisition::channel_count == 3U, "Gyro acquisition records three channels");
#endif
#endif

#if DEBUG_TUNE
// Keep Studio watch paths identical to big_head's global PID tuning variables.
volatile robot::cfg::pid_params yaw_pos_tuning = robot::cfg::yaw_axis.pos;
volatile robot::cfg::pid_params yaw_spd_tuning = robot::cfg::yaw_axis.vel;
volatile robot::cfg::ff_params yaw_ff_tuning = robot::cfg::yaw_axis.ff;
volatile robot::cfg::pid_params pitch_pos_tuning = robot::cfg::pitch_axis.pos;
volatile robot::cfg::pid_params pitch_spd_tuning = robot::cfg::pitch_axis.vel;
volatile float pitch_gravity_gain = robot::cfg::pitch_axis.ff.gravity_gain;

namespace robot::debug
{
// The debugger writes these values. Only the Gimbal thread applies them.
volatile cfg::fold_tuning debug_fold = cfg::fold.tuning;

// Flat symbols for Studio. Only the Gimbal thread writes these samples.
volatile float yaw_pos_ref = 0.0f;
volatile float yaw_pos_fdb = 0.0f;
volatile float yaw_vel_ref = 0.0f;
volatile float yaw_vel_fdb = 0.0f;
volatile float yaw_imu = 0.0f;
volatile float pitch_pos_ref = 0.0f;
volatile float pitch_pos_fdb = 0.0f;
volatile float pitch_vel_ref = 0.0f;
volatile float pitch_vel_fdb = 0.0f;
// Raw DJI current units: PID result, encoded command and measured motor current.
volatile float trigger_pid_output = 0.0f;
volatile float trigger_current_cmd = 0.0f;
volatile float trigger_current_fdb = 0.0f;
} // namespace robot::debug
#endif

namespace
{
motor::dji::m3508 fric_left{motor::dji::m3508::gear_ratio::direct_drive};
motor::dji::m3508 fric_right{motor::dji::m3508::gear_ratio::direct_drive};
motor::dji::m2006 trigger;
motor::dji::manager shooter_motors;

constexpr motor::dm::config_t yaw_config{robot::cfg::yaw_position_limit,
    robot::cfg::dm_velocity_limit, robot::cfg::dm_torque_limit, 1.0f, true};
motor::dm::dm4310 yaw_motor{yaw_config, motor::dm::firmware_mode::mit};
constexpr motor::dm::config_t pitch_config{robot::cfg::dm_position_limit,
    robot::cfg::dm_velocity_limit, robot::cfg::dm_torque_limit, 1.0f, true};
motor::dm::dm4310 pitch_motor{pitch_config, motor::dm::firmware_mode::mit};
constexpr motor::dm::config_t fold_config{robot::cfg::dm_position_limit,
    robot::cfg::dm_velocity_limit, robot::cfg::dm_torque_limit, 1.0f, false};
motor::dm::dm4310 fold_motor{fold_config, motor::dm::firmware_mode::mit};
motor::dm::manager gimbal_motors;
bool yaw_enabled = false;
bool pitch_enabled = false;
bool fold_enabled = false;

#if DEBUG_TUNE
void apply_axis_tuning(robot::gimbal::pid_axis& axis,
    const volatile robot::cfg::pid_params& position, const volatile robot::cfg::pid_params& velocity)
{
    axis.set_pid_params({position.kp, position.ki, position.kd, position.max_iout},
        {velocity.kp, velocity.ki, velocity.kd, velocity.max_iout});
}

void apply_tuning(robot::gimbal::pid_axis& yaw, robot::gimbal::pid_axis& pitch,
    robot::gimbal::controller& gimbal)
{
    using namespace robot::debug;
    apply_axis_tuning(yaw, yaw_pos_tuning, yaw_spd_tuning);
    yaw.set_ff_params({yaw_ff_tuning.lead_time_s, yaw_ff_tuning.inertia, yaw_ff_tuning.damping,
        yaw_ff_tuning.gravity_gain, yaw_ff_tuning.cmd_per_torque,
        yaw_ff_tuning.coulomb_friction, yaw_ff_tuning.friction_smoothing_speed});
    apply_axis_tuning(pitch, pitch_pos_tuning, pitch_spd_tuning);
    pitch.set_gravity_gain(pitch_gravity_gain);
    gimbal.set_fold_tuning({{debug_fold.mit.kp, debug_fold.mit.kd},
        {debug_fold.pitch_hold.kp, debug_fold.pitch_hold.kd}, debug_fold.speed,
        debug_fold.pitch_speed});
}
#endif

void configure_speed_pid(motor::dji::motor& instance, const robot::cfg::pid_params& config)
{
    instance.speed_pid.tune(config.kp, config.ki, config.kd);
    instance.speed_pid.max_iout = config.max_iout;
}

void apply(motor::dji::motor& instance, const robot::motor_command& command)
{
    instance.motor_mode = command.mode;
    instance.cmd = command.cmd;
    if (command.mode == motor::mode::relax)
    {
        instance.speed_pid.reset_state(0.0f, instance.fdb.velocity);
    }
}

void apply(motor::dm::motor& instance, const robot::motor_command& command, bool& enabled)
{
    instance.motor_mode = command.mode;
    instance.cmd = command.cmd;
    if (command.mode == motor::mode::relax)
    {
        enabled = false;
    }
    else if (!enabled)
    {
        enabled = gimbal_motors.special(instance, motor::dm::special_command::enable);
    }
}

void select_motor_test(robot::gimbal_output& output)
{
    using target = robot::cfg::motor_test_target;
    if constexpr (robot::cfg::motor_test != target::none)
    {
        output = {};
        switch (robot::cfg::motor_test)
        {
            case target::fric_left:
                output.shooter.fric_left.mode = motor::mode::vel;
                output.shooter.fric_left.cmd.velocity = robot::cfg::motor_test_velocity;
                break;
            case target::fric_right:
                output.shooter.fric_right.mode = motor::mode::vel;
                output.shooter.fric_right.cmd.velocity = robot::cfg::motor_test_velocity;
                break;
            case target::trigger:
                output.shooter.trigger.mode = motor::mode::vel;
                output.shooter.trigger.cmd.velocity = robot::cfg::motor_test_velocity;
                break;
            case target::yaw:
                output.gimbal.yaw.mode = motor::mode::torque;
                output.gimbal.yaw.cmd.torque = robot::cfg::motor_test_torque;
                break;
            case target::pitch:
                output.gimbal.pitch.mode = motor::mode::torque;
                output.gimbal.pitch.cmd.torque = robot::cfg::motor_test_torque;
                break;
            case target::fold:
                output.gimbal.fold.mode = motor::mode::torque;
                output.gimbal.fold.cmd.torque = robot::cfg::motor_test_torque;
                break;
            default:
                break;
        }
    }
}
} // namespace

bool gimbal_motors_register() noexcept
{
    using namespace robot;

    configure_speed_pid(fric_left, cfg::fric_speed_pid);
    configure_speed_pid(fric_right, cfg::fric_speed_pid);
    configure_speed_pid(trigger, cfg::trigger_speed_pid);
    if (!shooter_motors.register_motor(fric_left, cfg::shooter_can.instance, cfg::fric_left_id) ||
        !shooter_motors.register_motor(fric_right, cfg::shooter_can.instance, cfg::fric_right_id) ||
        !shooter_motors.register_motor(trigger, cfg::shooter_can.instance, cfg::trigger_id) ||
        
        !gimbal_motors.register_motor(
            yaw_motor, cfg::gimbal_can.instance, cfg::yaw_control_id, cfg::yaw_feedback_id) ||
        !gimbal_motors.register_motor(
            pitch_motor, cfg::gimbal_can.instance, cfg::pitch_control_id, cfg::pitch_feedback_id) ||
        !gimbal_motors.register_motor(
            fold_motor, cfg::gimbal_can.instance, cfg::fold_control_id, cfg::fold_feedback_id))
    {
        return false;
    }
    return gimbal_motors.set_tx_period(fold_motor, cfg::fold_tx_period_us);
}

void gimbal_thread_entry(ULONG)
{
    using namespace robot;

    gimbal::pid_axis yaw(cfg::yaw_axis);
    gimbal::pid_axis pitch(cfg::pitch_axis);
    gimbal::controller gimbal(yaw, pitch, cfg::control.gimbal);
    gimbal_control control(gimbal, cfg::control);
    auto sensors = gimbal_inputs.subscribe();
    // An absent subscription can never deliver valid feedback or disarm commands.
    if (!sensors.valid())
    {
        return;
    }

#if ENABLE_ACQUISITION
    acquisition::init();
#endif

    gimbal_input input{};
#if ENABLE_ACQUISITION && !DEBUG_ID_PITCH && !DEBUG_YAW_ID
    uint32_t last_gyro_sequence = 0;
#endif
    uint32_t previous_ms = HAL_GetTick();
    for (;;)
    {
        sensors.read(input);
        input.received_ms = HAL_GetTick();
        shooter_motors.update_feedback(fric_left);
        shooter_motors.update_feedback(fric_right);
        shooter_motors.update_feedback(trigger);

        gimbal_motors.update_feedback(yaw_motor);
        gimbal_motors.update_feedback(pitch_motor);
        gimbal_motors.update_feedback(fold_motor);

        input.gimbal.yaw = read_motor(yaw_motor);
        input.gimbal.pitch = read_motor(pitch_motor);
        input.gimbal.fold = read_motor(fold_motor);
        input.shooter.fric_left = read_motor(fric_left);
        input.shooter.fric_right = read_motor(fric_right);
        input.shooter.trigger = read_motor(trigger);
#if ENABLE_ACQUISITION && !DEBUG_ID_PITCH && !DEBUG_YAW_ID
        if (input.attitude.device == imu::attitude::source::bmi088 && input.attitude.online &&
            input.attitude.sequence != last_gyro_sequence)
        {
            last_gyro_sequence = input.attitude.sequence;
            const auto& gyro_raw = input.attitude.gyro_raw;
            acquisition::record({input.attitude.accel_raw.x, input.attitude.accel_raw.y,
                input.attitude.accel_raw.z});
            // acquisition::record({gyro_raw.x, gyro_raw.y, gyro_raw.z});
        }
#endif
        input.now_ms = HAL_GetTick();
        input.dt_s = static_cast<float>(input.now_ms - previous_ms) * 0.001f;
        previous_ms = input.now_ms;

        auto output = control.update(input);
        select_motor_test(output);
#if DEBUG_YAW_ID
        // HINT: Record the final motor-coordinate torque within the DM encoding range.
        auto& yaw_command = output.gimbal.yaw;
        if (yaw_command.mode == motor::mode::torque)
        {
            yaw_command.cmd.torque =
                std::clamp(yaw_command.cmd.torque, -cfg::dm_torque_limit, cfg::dm_torque_limit);
        }
        yaw_torque_cmd = yaw_command.mode == motor::mode::relax ? 0.0f : yaw_command.cmd.torque;
#if ENABLE_ACQUISITION
        acquisition::record({yaw_torque_cmd, yaw_gyro});
#endif
#endif
#if DEBUG_ID_PITCH
        // HINT: Sample after all command overrides and enforce the motor's actual torque range.
        auto& pitch_command = output.gimbal.pitch;
        if (pitch_command.mode == motor::mode::torque)
        {
            pitch_command.cmd.torque =
                std::clamp(pitch_command.cmd.torque, -cfg::dm_torque_limit, cfg::dm_torque_limit);
        }
        pitch_torque_cmd =
            pitch_command.mode == motor::mode::relax ? 0.0f : pitch_command.cmd.torque;
#if ENABLE_ACQUISITION
        acquisition::record({pitch_torque_cmd, pitch_gyro});
#endif
#endif
        // output.gimbal.yaw={};
        // output.gimbal.pitch={};
        apply(fric_left, output.shooter.fric_left);
        apply(fric_right, output.shooter.fric_right);
        apply(trigger, output.shooter.trigger);
        apply(yaw_motor, output.gimbal.yaw, yaw_enabled);
        apply(pitch_motor, output.gimbal.pitch, pitch_enabled);
        apply(fold_motor, output.gimbal.fold, fold_enabled);

        shooter_motors.update();
        gimbal_motors.update();
        const uint32_t now_us = HAL_GetTick() * 1000U;
        shooter_motors.transmit(now_us);
        gimbal_motors.transmit(now_us);

        // Manager update advances health without consuming another CAN frame.
        input.gimbal.yaw.state = yaw_motor.motor_state;
        input.gimbal.pitch.state = pitch_motor.motor_state;
        input.gimbal.fold.state = fold_motor.motor_state;
        input.shooter.fric_left.state = fric_left.motor_state;
        input.shooter.fric_right.state = fric_right.motor_state;
        input.shooter.trigger.state = trigger.motor_state;
        gimbal_feedback.publish({input.received_ms, input.gimbal, input.shooter.fric_left,
            input.shooter.fric_right, input.shooter.trigger});
        gimbal_outputs.publish(output);

#if DEBUG_TUNE
        const auto sample = yaw.read_signals();
        debug::yaw_pos_ref = sample.pos_ref;
        debug::yaw_pos_fdb = sample.pos_fdb;
        debug::yaw_vel_ref = sample.vel_ref;
        debug::yaw_vel_fdb = sample.vel_fdb;
        debug::yaw_imu = input.attitude.total_yaw;
        const auto pitch_sample = pitch.read_signals();
        debug::pitch_pos_ref = pitch_sample.pos_ref;
        debug::pitch_pos_fdb = pitch_sample.pos_fdb;
        debug::pitch_vel_ref = pitch_sample.vel_ref;
        debug::pitch_vel_fdb = pitch_sample.vel_fdb;
        debug::trigger_pid_output = trigger.speed_pid.result;
        debug::trigger_current_cmd = static_cast<float>(trigger.output());
        debug::trigger_current_fdb = static_cast<float>(trigger.fdb.torque_current_raw);
        apply_tuning(yaw, pitch, gimbal);
#endif
        tx_thread_sleep(cfg::gimbal_thread.period_ticks);
    }
}
