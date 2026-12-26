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

#if ENABLE_ACQUISITION
#include "acquisition.hpp"
static_assert(acquisition::channel_count == 2U, "Gimbal acquisition records two IMU channels");
#endif

#if DEBUG_TUNE
namespace robot::debug
{
struct axis_tune
{
    cfg::pid_params position_pid;
    cfg::pid_params velocity_pid;
};

// The debugger writes these values. Only the Gimbal thread applies them.
volatile axis_tune debug_yaw{cfg::yaw_axis.pos, cfg::yaw_axis.vel};
volatile axis_tune debug_pitch{cfg::pitch_axis.pos, cfg::pitch_axis.vel};
volatile cfg::fold_tuning debug_fold = cfg::fold.tuning;
} // namespace robot::debug
#endif

namespace
{
motor::dji::m3508 fric_left{motor::dji::m3508::gear_ratio::direct_drive};
motor::dji::m3508 fric_right{motor::dji::m3508::gear_ratio::direct_drive};
motor::dji::m2006 trigger;
motor::dji::manager shooter_motors;

constexpr motor::dm::config_t dm_config{robot::cfg::dm_position_limit,
    robot::cfg::dm_velocity_limit, robot::cfg::dm_torque_limit, 1.0f, true};
motor::dm::dm4310 yaw_motor{dm_config, motor::dm::firmware_mode::mit};
motor::dm::dm4310 pitch_motor{dm_config, motor::dm::firmware_mode::mit};
constexpr motor::dm::config_t fold_config{robot::cfg::dm_position_limit,
    robot::cfg::dm_velocity_limit, robot::cfg::dm_torque_limit, 1.0f, false};
motor::dm::dm4310 fold_motor{fold_config, motor::dm::firmware_mode::mit};
motor::dm::manager gimbal_motors;
bool yaw_enabled = false;
bool pitch_enabled = false;
bool fold_enabled = false;

#if DEBUG_TUNE
void apply_axis_tuning(robot::gimbal::pid_axis& axis, const volatile robot::debug::axis_tune& gains)
{
    const auto& position = gains.position_pid;
    const auto& velocity = gains.velocity_pid;
    axis.set_pid_params({position.kp, position.ki, position.kd, position.max_iout},
        {velocity.kp, velocity.ki, velocity.kd, velocity.max_iout});
}

void apply_tuning(robot::gimbal::pid_axis& yaw, robot::gimbal::pid_axis& pitch,
    robot::gimbal::controller& gimbal)
{
    using namespace robot::debug;
    apply_axis_tuning(yaw, debug_yaw);
    apply_axis_tuning(pitch, debug_pitch);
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
#if ENABLE_ACQUISITION
        acquisition::record({input.attitude.temperature, input.attitude.gyro.z});
#endif
        input.now_ms = HAL_GetTick();
        input.dt_s = static_cast<float>(input.now_ms - previous_ms) * 0.001f;
        previous_ms = input.now_ms;

        auto output = control.update(input);
        select_motor_test(output);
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
        apply_tuning(yaw, pitch, gimbal);
#endif
        tx_thread_sleep(cfg::gimbal_thread.period_ticks);
    }
}
