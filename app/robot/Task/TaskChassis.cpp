#include "control/control.hpp"
#include "configs/robot_config.hpp"
#include "dji_manager.hpp"
#include "m3508.hpp"
#include "main.h"
#include "tx_api.h"

namespace
{
motor::dji::m3508 wheel_lf{motor::dji::m3508::gear_ratio::xroll_gearbox};
motor::dji::m3508 wheel_lb{motor::dji::m3508::gear_ratio::xroll_gearbox};
motor::dji::m3508 wheel_rb{motor::dji::m3508::gear_ratio::xroll_gearbox};
motor::dji::m3508 wheel_rf{motor::dji::m3508::gear_ratio::xroll_gearbox};
motor::dji::manager chassis_motors;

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

void select_motor_test(robot::chassis::output& output)
{
    using target = robot::cfg::motor_test_target;
    if constexpr (robot::cfg::motor_test != target::none)
    {
        output = {};
        robot::motor_command* selected = nullptr;
        switch (robot::cfg::motor_test)
        {
            case target::wheel_lf:
                selected = &output.wheel_lf;
                break;
            case target::wheel_lb:
                selected = &output.wheel_lb;
                break;
            case target::wheel_rb:
                selected = &output.wheel_rb;
                break;
            case target::wheel_rf:
                selected = &output.wheel_rf;
                break;
            default:
                break;
        }
        if (selected)
        {
            selected->mode = motor::mode::vel;
            selected->cmd.velocity = robot::cfg::motor_test_velocity;
        }
    }
}
} // namespace

bool chassis_motors_register() noexcept
{
    using namespace robot;

    configure_speed_pid(wheel_lf, cfg::wheel_speed_pid);
    configure_speed_pid(wheel_lb, cfg::wheel_speed_pid);
    configure_speed_pid(wheel_rb, cfg::wheel_speed_pid);
    configure_speed_pid(wheel_rf, cfg::wheel_speed_pid);
    return chassis_motors.register_motor(wheel_lf, cfg::chassis_can.instance, cfg::wheel_lf_id) &&
           chassis_motors.register_motor(wheel_lb, cfg::chassis_can.instance, cfg::wheel_lb_id) &&
           chassis_motors.register_motor(wheel_rb, cfg::chassis_can.instance, cfg::wheel_rb_id) &&
           chassis_motors.register_motor(wheel_rf, cfg::chassis_can.instance, cfg::wheel_rf_id);
}

void chassis_thread_entry(ULONG)
{
    using namespace robot;

    chassis_control control(cfg::control);
    auto sensors = chassis_inputs.subscribe();
    // An absent subscription can never deliver valid feedback or disarm commands.
    if (!sensors.valid())
    {
        return;
    }

    chassis_input input{};
    uint32_t previous_ms = HAL_GetTick();
    for (;;)
    {
        sensors.read(input);
        input.received_ms = HAL_GetTick();
        chassis_motors.update_feedback(wheel_lf);
        chassis_motors.update_feedback(wheel_lb);
        chassis_motors.update_feedback(wheel_rb);
        chassis_motors.update_feedback(wheel_rf);

        input.chassis.wheel_lf = read_motor(wheel_lf);
        input.chassis.wheel_lb = read_motor(wheel_lb);
        input.chassis.wheel_rb = read_motor(wheel_rb);
        input.chassis.wheel_rf = read_motor(wheel_rf);
        input.now_ms = HAL_GetTick();
        input.dt_s = static_cast<float>(input.now_ms - previous_ms) * 0.001f;
        previous_ms = input.now_ms;

        auto output = control.update(input);
        select_motor_test(output);
        apply(wheel_lf, output.wheel_lf);
        apply(wheel_lb, output.wheel_lb);
        apply(wheel_rb, output.wheel_rb);
        apply(wheel_rf, output.wheel_rf);

        chassis_motors.update();
        chassis_motors.transmit(HAL_GetTick() * 1000U);

        // Manager update advances health without consuming another CAN frame.
        input.chassis.wheel_lf.state = wheel_lf.motor_state;
        input.chassis.wheel_lb.state = wheel_lb.motor_state;
        input.chassis.wheel_rb.state = wheel_rb.motor_state;
        input.chassis.wheel_rf.state = wheel_rf.motor_state;
        chassis_feedback.publish({input.received_ms, input.chassis});
        chassis_outputs.publish(output);
        tx_thread_sleep(cfg::chassis_thread.period_ticks);
    }
}
