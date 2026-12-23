#include "control/control.hpp"
#include "Service/vision.hpp"
#include "configs/robot_config.hpp"
#include "referee.hpp"
#include "remoter_receiver.hpp"
#include "user_config.hpp"
#include "main.h"
#include "tx_api.h"

#include <atomic>
#include <cmath>
#include <optional>

namespace
{
std::atomic<uint32_t> shot_count{0};
static_assert(std::atomic<uint32_t>::is_always_lock_free);

robot::remote::controller remote_control(robot::cfg::remote);
robot::remote::input remote_input{};
bool remote_ready = false;

// The existing receiver calls Decode from Input's read(), after restoring interrupts.
// Only successful decodes advance events; read() may otherwise return the same cached value.
pnxtypes::status decode_remote(const uint8_t* bytes, uint16_t size, remotes::reading& value)
{
    const auto result = remotes::vt03::decode(bytes, size, value);
    if (result == pnxtypes::status::ok && remotes::enabled())
    {
        remote_input = {value, remote_ready, remote_input.sequence + 1U, HAL_GetTick()};
        remote_control.on_frame(remote_input);
    }
    return result;
}

using remote_receiver = remotes::receiver<remotes::vt03::frame_size, decode_remote>;
// UART retains this instance and DMA buffer; only Input calls read().
std::optional<remote_receiver> receiver;
memory::buffer<64> remote_dma RAM_D1_BSS;

struct referee_samples
{
    referee::sample<GameRobotStatus_t> robot_status{};
    referee::sample<PowerHeatData_t> power_heat{};
    referee::sample<ShootData_t> shoot{};
    bool shoot_seen = false;
};

struct head_switch
{
    robot::chassis::head active = robot::chassis::head::front;
    robot::chassis::head target = robot::chassis::head::front;
    float yaw_target = 0.0f; // continuous world yaw; fixed when the turn starts
    bool turning = false;
};

void update_head(robot::remote::command& command, const robot::gimbal_sample& motors,
    const imu::attitude::state& attitude, uint32_t now_ms, head_switch& state)
{
    using namespace robot;
    auto& request = command.chassis;
    const bool requested = request.ifturn;
    request.ifturn = false;
    request.head = state.active;
    if (!command.armed)
    {
        state.turning = false;
        return;
    }
    if (!state.turning && !requested)
    {
        return;
    }

    const auto& yaw = motors.gimbal.yaw;
    // Match Gimbal's ZYX world yaw rate; joint speed also includes chassis motion.
    const float cos_pitch = std::cos(attitude.pitch);
    const float yaw_rate =
        (std::sin(attitude.roll) * attitude.gyro.y + std::cos(attitude.roll) * attitude.gyro.z) /
        cos_pitch;
    const bool valid = yaw.state == motor::state::online &&
                       motors.gimbal.pitch.state == motor::state::online && attitude.online &&
                       attitude.stage == imu::attitude::phase::running &&
                       now_ms - motors.received_ms <= cfg::control.feedback_timeout_ms &&
                       now_ms - attitude.received_ms <= cfg::gimbal.attitude_timeout_ms &&
                       std::isfinite(attitude.total_yaw) &&
                       std::abs(attitude.pitch) < math::pi / 2.0f && cos_pitch >= 0.01f &&
                       std::isfinite(yaw_rate);
    if (!valid)
    {
        if (state.turning)
        {
            // Keep the pending head until feedback returns or the operator disarms.
            request.enabled = false;
            command.gimbal.mode = gimbal::mode::off;
            command.shooter.enabled = false;
        }
        return;
    }

    const auto& config = cfg::chassis;
    if (!state.turning)
    {
        state.target = state.active == chassis::head::front ? chassis::head::rear :
                                                            chassis::head::front;
        // Preserve the current viewing offset: front->rear is +pi, rear->front is -pi.
        const float delta = state.target == chassis::head::rear ? math::pi : -math::pi;
        state.yaw_target = attitude.total_yaw + delta;
        state.turning = true;
    }

    const float error = state.yaw_target - attitude.total_yaw;
    if (std::abs(error) <= config.turn_tolerance &&
        std::abs(yaw_rate) <= config.turn_rate_tolerance)
    {
        state.active = state.target;
        state.turning = false;
        request.head = state.active;
        return;
    }

    request.mode = chassis::mode::decoupled;
    request.vx = 0.0f;
    request.vy = 0.0f;
    request.wz = 0.0f;
    command.gimbal.mode = gimbal::mode::turn;
    command.gimbal.yaw_target = state.yaw_target;
}

void update_referee(robot::gimbal_input& input, referee_samples& samples)
{
    const bool status_ready = referee::read(samples.robot_status);
    const bool heat_ready = referee::read(samples.power_heat);
    const bool shoot_ready = referee::read(samples.shoot);
    const auto link = referee::read();

    auto& shooter = input.shooter;
    shooter.heat = samples.power_heat.data.shoot_id1_17mm_cooling_heat;
    shooter.heat_limit = samples.robot_status.data.shooter_barrel_heat_limit;
    shooter.cooling_rate = samples.robot_status.data.shooter_barrel_cooling_value;
    shooter.heat_sequence = samples.power_heat.sequence;
    shooter.heat_valid = link.online && status_ready && heat_ready;

    auto& feedback = input.vision_feedback;
    const auto robot_id = samples.robot_status.data.robot_id;
    const bool red = robot_id >= 1 && robot_id <= 9;
    const bool blue = robot_id >= 101 && robot_id <= 109;
    feedback.detect_color = red; // Own red robots detect blue targets.
    if (shoot_ready && samples.shoot.data.shooter_id == 1 && samples.shoot.data.bullet_type == 1)
    {
        feedback.bullet_speed = samples.shoot.data.bullet_speed;
        samples.shoot_seen = true;
    }
    feedback.bullet_count = static_cast<uint16_t>(shot_count.load(std::memory_order_relaxed));
    // ShootData is event-driven; keep its last speed while the referee link is online.
    feedback.valid = link.online && status_ready && (red || blue) && samples.shoot_seen;
}
} // namespace

// Registered by app_start. Referee worker context: no blocking, no retained sample reference.
void referee_shoot_received(const referee::sample<ShootData_t>& sample)
{
    if (sample.data.shooter_id == 1 && sample.data.bullet_type == 1)
    {
        shot_count.fetch_add(1U, std::memory_order_relaxed);
    }
}

void input_thread_entry(ULONG)
{
    using namespace robot;

    auto gimbal_source = gimbal_feedback.subscribe();
    auto attitude = imu::attitude::output.subscribe();
    auto targets = vision::targets.subscribe();
    if (!gimbal_source.valid() || !attitude.valid() || !targets.valid())
    {
        return;
    }

    gimbal_sample gimbal_motors{};
    gimbal_input gimbal{};
    chassis_input chassis{};
    referee_samples referee_data{};
    head_switch heading{};
    auto line = user_config::vt03_line;
    line.baud_rate = cfg::vt03_baud_rate;
    bool started = receiver.emplace().start(user_config::vt03_uart, line, remote_dma) ==
                   pnxtypes::status::ok;
    uint32_t last_attempt_ms = HAL_GetTick();
    uint32_t previous_ms = HAL_GetTick();
    for (;;)
    {
        gimbal_source.read(gimbal_motors);
        attitude.read(gimbal.attitude);
        targets.read(gimbal.vision);
        const uint32_t now_ms = HAL_GetTick();
        const float dt_s = static_cast<float>(now_ms - previous_ms) * 0.001f;
        previous_ms = now_ms;

        const bool rx_ready = started &&
                              bsp::usart::rx_status(user_config::vt03_uart.instance) ==
                                  pnxtypes::status::ok;
        // Silence only expires the input. Restart UART only when startup/RX has failed.
        if (!rx_ready && now_ms - last_attempt_ms >= cfg::remote_retry_ms)
        {
            last_attempt_ms = now_ms;
            started = false;
            if (bsp::usart::stop_rx(user_config::vt03_uart.instance) == pnxtypes::status::ok)
            {
                // Original start() retains parser/cache state; reconstruct only after RX stops.
                started = receiver.emplace().start(user_config::vt03_uart, line, remote_dma) ==
                          pnxtypes::status::ok;
            }
        }

        remote_ready = rx_ready && dt_s <= cfg::control.max_dt_s;
        remote_input.online = remote_input.online && remote_ready && remotes::enabled() &&
                              now_ms - remote_input.received_ms <
                                  user_config::remoter::offline_timeout_ms;
        // Expire the previous session before consuming reconnection frames.
        remote_control.on_frame(remote_input);
        // This bool means online, not new frame. decode_remote handles each actual frame.
        const bool online = receiver->read(remote_input.value, now_ms,
            user_config::remoter::offline_timeout_ms);
        remote_input.online = remote_input.online && online && remote_ready && remotes::enabled();
        auto command = remote_control.update(remote_input, dt_s);
        // Consume R synchronously; only persistent turn targets cross latest-value topics.
        update_head(command, gimbal_motors, gimbal.attitude, now_ms, heading);
        gimbal.remote = command;
        chassis.remote = command;
        chassis.yaw = gimbal_motors.gimbal.yaw;
        chassis.yaw_received_ms = gimbal_motors.received_ms;
        update_referee(gimbal, referee_data);
        gimbal.now_ms = HAL_GetTick();

        // Preserve source timestamps and cumulative events if a consumer skips a publication.
        gimbal_inputs.publish(gimbal);
        chassis_inputs.publish(chassis);

        const auto telemetry = vision::make_telemetry(gimbal);
        if (telemetry.valid)
        {
            vision::telemetry.publish(telemetry);
        }
        tx_thread_sleep(cfg::input_thread.period_ticks);
    }
}
