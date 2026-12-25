#include "configs/build_config.hpp"
#include "configs/robot_config.hpp"
#include "control/control.hpp"
#include "bsp_can.hpp"
#include "led.hpp"
#include "main.h"
#include "tx_api.h"

namespace
{
// Blink count follows the physical connector, even when motor groups change buses.
constexpr bsp::can::handle buses[]{
    bsp::can::handle::fdcan1, bsp::can::handle::fdcan2, bsp::can::handle::fdcan3};

constexpr uint8_t bus_mask(bsp::can::handle instance)
{
    for (uint8_t bus = 0; bus < 3; ++bus)
    {
        if (buses[bus] == instance)
        {
            return 1U << bus;
        }
    }
    return 0;
}

bool offline(const robot::motor_feedback& motor)
{
    return motor.state == motor::state::offline;
}

uint8_t bus_off_mask()
{
    uint8_t mask = 0;
    for (uint8_t bus = 0; bus < 3; ++bus)
    {
        if (bsp::can::current_status(buses[bus]) == pnxtypes::status::error)
        {
            mask |= 1U << bus;
        }
    }
    return mask;
}

uint8_t fifo_error_mask(bsp::can::fifo_counters (&previous)[3])
{
    uint8_t mask = 0;
    for (uint8_t bus = 0; bus < 3; ++bus)
    {
        bsp::can::fifo_counters current{};
        if (bsp::can::read_fifo_counters(buses[bus], current) != pnxtypes::status::ok)
        {
            continue;
        }
        if (current.tx_full != previous[bus].tx_full ||
            current.rx_lost != previous[bus].rx_lost)
        {
            mask |= 1U << bus;
        }
        previous[bus] = current;
    }
    return mask;
}

uint8_t device_timeout_mask(
    const robot::gimbal_sample& gimbal, const robot::chassis_sample& chassis)
{
    uint8_t mask = 0;
    if (offline(gimbal.fric_left) || offline(gimbal.fric_right) || offline(gimbal.trigger))
    {
        mask |= bus_mask(robot::cfg::shooter_can.instance);
    }
    if (offline(chassis.chassis.wheel_lf) || offline(chassis.chassis.wheel_lb) ||
        offline(chassis.chassis.wheel_rb) || offline(chassis.chassis.wheel_rf))
    {
        mask |= bus_mask(robot::cfg::chassis_can.instance);
    }
    if (offline(gimbal.gimbal.yaw) || offline(gimbal.gimbal.pitch) ||
        offline(gimbal.gimbal.fold))
    {
        mask |= bus_mask(robot::cfg::gimbal_can.instance);
    }
    return mask;
}

void show_code(led::color color, uint8_t count)
{
    for (uint8_t i = 0; i < count; ++i)
    {
        led::on(color);
        tx_thread_sleep(robot::cfg::debug_pulse_ticks);
        led::all_off();
        tx_thread_sleep(robot::cfg::debug_pulse_ticks);
    }
    tx_thread_sleep(robot::cfg::debug_code_gap_ticks);
}

bool show_mask(led::color color, uint8_t mask)
{
    bool shown = false;
    for (uint8_t bus = 0; bus < 3; ++bus)
    {
        if (mask & (1U << bus))
        {
            show_code(color, bus + 1U);
            shown = true;
        }
    }
    return shown;
}

bool imu_initializing(const imu::attitude::state& attitude, bool received)
{
    if (!received)
    {
        return true;
    }
    return attitude.stage == imu::attitude::phase::starting ||
           attitude.stage == imu::attitude::phase::warming ||
           attitude.stage == imu::attitude::phase::calibrating;
}

bool imu_fault(const imu::attitude::state& attitude, bool received, uint32_t now_ms)
{
    if (!received)
    {
        return false;
    }
    if (attitude.stage == imu::attitude::phase::fault ||
        attitude.stage == imu::attitude::phase::offline)
    {
        return true;
    }
    if (attitude.stage != imu::attitude::phase::running)
    {
        return false;
    }
    return !attitude.online || attitude.result != pnxtypes::status::ok ||
           now_ms - attitude.received_ms > robot::cfg::debug_imu_timeout_ms;
}
} // namespace

void debug_thread_entry(ULONG)
{
    using namespace robot;

    auto gimbal_source = gimbal_feedback.subscribe();
    auto chassis_source = chassis_feedback.subscribe();
    auto attitude_source = imu::attitude::output.subscribe();
    if (!gimbal_source.valid() || !chassis_source.valid() || !attitude_source.valid())
    {
        return;
    }

    gimbal_sample gimbal{};
    chassis_sample chassis{};
    imu::attitude::state attitude{};
    bsp::can::fifo_counters fifo_previous[3]{};
    bool attitude_received = false;
    bool green = false;
    led::init();
    for (;;)
    {
        gimbal_source.read(gimbal);
        chassis_source.read(chassis);
        if (attitude_source.read(attitude) == pnxtypes::status::ok)
        {
            attitude_received = true;
        }

        const uint8_t p1 = bus_off_mask();
        const uint8_t p2 = fifo_error_mask(fifo_previous) & ~p1;
        const uint8_t p3 = device_timeout_mask(gimbal, chassis) & ~(p1 | p2);
        const bool imu_fault_shown = imu_fault(attitude, attitude_received, HAL_GetTick());
        const bool p1_shown = show_mask(led::color::red, p1);
        const bool p2_shown = show_mask(led::color::yellow, p2);
        const bool p3_shown = show_mask(led::color::blue, p3);
        if (imu_fault_shown)
        {
            show_code(led::color::white, 1);
        }
        const bool fault = p1_shown || p2_shown || p3_shown || imu_fault_shown;
        if (fault)
        {
            green = false;
            continue;
        }
        if (imu_initializing(attitude, attitude_received))
        {
            led::on(led::color::white);
            green = false;
            tx_thread_sleep(cfg::debug_thread.period_ticks);
            continue;
        }
        if (!green)
        {
            led::on(led::color::green);
            green = true;
        }
        tx_thread_sleep(cfg::debug_thread.period_ticks);
    }
}
