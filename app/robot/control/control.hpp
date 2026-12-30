#pragma once

#include "attitude.hpp"
#include "motor.hpp"
#include "remoter.hpp"
#include "pid.hpp"
#include "msg.hpp"
#include "configs/config_types.hpp"
#include "configs/build_config.hpp"

#if DEBUG_ID_PITCH
#include "../../../tools/identification/pitch.hpp"
#endif
#if DEBUG_YAW_ID
#include "../../../tools/identification/yaw.hpp"
#endif

#include <cstdint>
#include <limits>

namespace robot
{
    struct motor_feedback
    {
        motor::state state = motor::state::offline;
        motor::feedback_t fdb{};
    };

    inline motor_feedback read_motor(const motor::motor& instance)
    {
        // A new CAN frame marks the motor online before this cycle's health_tick().
        auto state = instance.motor_state;
        if (state == motor::state::online && instance.is_blocked())
        {
            state = motor::state::blocked;
        }
        return {state, instance.fdb};
    }

    struct motor_command
    {
        // current/voltage keep the driver's raw units; mode must be supported by the motor.
        motor::mode mode = motor::mode::relax;
        motor::command_t cmd{};
    };

    namespace vision
    {
        struct feedback
        {
            bool detect_color = false;
            // m/s; unavailable or invalid measurements use the configured telemetry default.
            float bullet_speed = 0.0f;
        };

        struct target
        {
            bool fire = false;
            // rad, rad/s, rad/s^2; use the same frame as the gimbal attitude.
            float yaw = 0.0f;
            float yaw_vel = 0.0f;
            float yaw_acc = 0.0f;
            float pitch = 0.0f;
            float pitch_vel = 0.0f;
            float pitch_acc = 0.0f;

            uint32_t sequence = 0;
            uint32_t received_ms = 0;
            bool valid = false;
        };
    } // namespace vision

    namespace gimbal
    {
        enum class mode : uint8_t
        {
            off,
            manual,
            autoaim,
            turn,
        };

        struct command
        {
            gimbal::mode mode = gimbal::mode::off;
            // Manual angular rates, rad/s.
            float yaw_rate = 0.0f;
            float pitch_rate = 0.0f;
            // Per-frame displacements, rad; the producer must not replay cached mouse input.
            float yaw_delta = 0.0f;
            float pitch_delta = 0.0f;
            bool fold_requested = false; // true requests DOWN, false requests UP
            bool aim_rune = false; // F toggle request; rune aiming is not implemented yet.
            float yaw_target = 0.0f; // continuous world yaw, rad; used in turn mode
        };

        struct feedback
        {
            motor_feedback yaw{};
            motor_feedback pitch{};
            motor_feedback fold{};
        };

        struct output
        {
            motor_command yaw{};
            motor_command pitch{};
            motor_command fold{};
        };

        struct status
        {
            bool ready = false;
            bool aimed = false;//电控误差小
            // Accepted, fresh vision target permits firing; not the operator's fire request.
            bool fire_allowed = false;//视觉开火
            bool vision_available = false; // A fresh target exists; fire_allowed still requires mode 2.
        };

        struct result
        {
            output command{};
            status state{};
        };

        struct axis_ref
        {
            float pos = 0.0f; // rad
            float vel = 0.0f; // rad/s
            float acc = 0.0f; // rad/s^2
            // Control laws that predict targets must also respect these position bounds.
            float min_pos = -std::numeric_limits<float>::infinity();
            float max_pos = std::numeric_limits<float>::infinity();
            float torque_ff = 0.0f; // MIT feedforward, N m
            float ff_velocity_weight = 1.0f;
            float ff_acceleration_weight = 1.0f;
        };

        struct axis_state
        {
            float pos = 0.0f; // rad
            float vel = 0.0f; // rad/s
        };

        struct axis_feedback
        {
            axis_state attitude{}; // World angle and Euler rate, in the axis_ref frame.
            axis_state motor{};    // Driver-reported angle and speed, in motor coordinates.
        };

        class axis_control
        {
        public:
            virtual ~axis_control() = default;

            virtual motor_command update(
                const axis_ref& ref, const axis_feedback& feedback, float dt_s) = 0;
            virtual void reset(const axis_feedback& feedback) = 0;
        };

        // MIT references are already in motor coordinates.
        class mit_axis final : public axis_control
        {
        public:
            explicit mit_axis(cfg::mit_params params) : params_(params)
            {
            }

            motor_command update(
                const axis_ref& ref, const axis_feedback& feedback, float dt_s) override;
            void reset(const axis_feedback&) override
            {
            }

        private:
            cfg::mit_params params_;
        };

        class controller
        {
        public:
            // Non-owning references; each axis controller must outlive this controller.
            controller(axis_control& yaw, axis_control& pitch, const cfg::gimbal_params& config);

            // Caller supplies finite positive dt_s; this module owns IMU/vision freshness.
            result update(const command& command, const imu::attitude::state& attitude,
                const vision::target& vision, const feedback& feedback, uint32_t now_ms, float dt_s);
            void reset(const imu::attitude::state& attitude, const feedback& motors);
            void set_fold_tuning(const cfg::fold_tuning& tuning);

        private:
            enum class fold_phase : uint8_t
            {
                idle,   // first sample after reset
                locked, // Fold feedback lost
                moving,
                up,
                down,
            };

            motor_command update_fold(bool requested, const motor_feedback& fold, float dt_s);
            float pitch_during_fold(float position) const;

            cfg::gimbal_params config_;
            axis_control& yaw_;
            axis_control& pitch_;
            float linkage_up_;
            float linkage_down_;
            fold_phase phase_ = fold_phase::idle;
            bool last_fold_request_ = false;
            float fold_ref_ = 0.0f;
            float pitch_hold_ref_ = 0.0f;
            axis_ref yaw_ref_{};
#if DEBUG_SINGLE_YAW_AXIS
            float yaw_wave_phase_ = 0.0f;
            float yaw_wave_center_ = 0.0f;
#endif
#if DEBUG_YAW_ID
            identification::yaw_experiment yaw_experiment_{};
#endif
            axis_ref pitch_ref_{};
#if DEBUG_ID_PITCH
            identification::pitch_experiment pitch_experiment_{};
            float pitch_id_center_ = 0.0f;
#endif
#if DEBUG_SINGLE_PITCH_AXIS
            float pitch_wave_phase_ = 0.0f;
            float pitch_wave_center_ = 0.0f;
#endif
            gimbal::mode mode_ = gimbal::mode::off;
        };

        class pid_axis final : public axis_control
        {
        public:
            explicit pid_axis(const cfg::axis_params& config);

            struct signals
            {
                float pos_ref;
                float pos_fdb;
                float vel_ref;
                float vel_fdb;
            };

            signals read_signals() const noexcept
            {
                return {pos_.ref, pos_.fdb, vel_.ref, vel_.fdb};
            }

            motor_command update(
                const axis_ref& ref, const axis_feedback& feedback, float dt_s) override;
            void reset(const axis_feedback& feedback) override;
            void set_pid_params(
                const cfg::pid_params& position, const cfg::pid_params& velocity) noexcept;
            void set_ff_params(const cfg::ff_params& params) noexcept
            {
                config_.ff = params;
            }
            void set_gravity_gain(float gain) noexcept
            {
                config_.ff.gravity_gain = gain;
            }

        private:
            cfg::axis_params config_;
            ::control::pid pos_;
            ::control::pid vel_;
        };
    } // namespace gimbal

    namespace shooter
    {
        struct command
        {
            bool enabled = false;
            bool fire = false; // one-cycle event in manual, held request in continuous mode
            bool continuous = false;
            bool aim_required = false;
            bool reverse = false;
            // X toggle request; speed selection is not implemented yet.
            bool high_frequency = false;
        };

        struct feedback
        {
            motor_feedback fric_left{};
            motor_feedback fric_right{};
            motor_feedback trigger{};

            float heat = 0.0f;
            float heat_limit = 0.0f;
            float cooling_rate = 0.0f;  // heat units/s, supplied by referee
            uint32_t heat_sequence = 0; // changes only when a new heat observation arrives
            // TaskInput checks referee online state and receipt of status/heat packets.
            bool heat_valid = false;
        };

        struct output
        {
            motor_command fric_left{};
            motor_command fric_right{};
            motor_command trigger{};
        };

        class controller
        {
        public:
            explicit controller(const cfg::shooter_params& config);

            // Caller supplies finite positive dt_s and fresh motor feedback.
            output update(const command& command, const feedback& feedback, const gimbal::status& aim,
                float dt_s);
            void reset(const feedback& feedback);

        private:
            cfg::shooter_params config_;
            bool continuous_ = false;
            bool aim_required_ = false;
            bool active_ = false;
            float fric_left_peak_ = 0.0f;
            float fric_right_peak_ = 0.0f;
            float heat_estimate_ = 0.0f;
            uint32_t heat_sequence_ = 0;
            bool heat_seen_ = false;
        };
    } // namespace shooter

    namespace chassis
    {
        enum class mode : uint8_t
        {
            follow,
            decoupled,
        };

        enum class head : uint8_t
        {
            front,
            rear,
        };

        struct request
        {
            bool enabled = false;
            // Gimbal/view frame: x forward, y left. Converted by chassis_control.
            float vx = 0.0f; // m/s
            float vy = 0.0f; // m/s
            float wz = 0.0f; // rad/s, used only in decoupled mode (including spin)
            chassis::mode mode = chassis::mode::follow;
            chassis::head head = chassis::head::front;
            bool ifturn = false; // R edge; TaskInput consumes it before publishing snapshots.
        };

        struct command
        {
            bool enabled = false;
            // Chassis frame: x forward, y left, positive wz counter-clockwise viewed from above.
            float vx = 0.0f; // m/s
            float vy = 0.0f; // m/s
            float wz = 0.0f; // rad/s
        };

        struct feedback
        {
            // Counter-clockwise viewed from above: LF, LB, RB, RF.
            motor_feedback wheel_lf{};
            motor_feedback wheel_lb{};
            motor_feedback wheel_rb{};
            motor_feedback wheel_rf{};
        };

        struct output
        {
            motor_command wheel_lf{};
            motor_command wheel_lb{};
            motor_command wheel_rb{};
            motor_command wheel_rf{};
        };

        class controller
        {
        public:
            explicit controller(const cfg::chassis_params& config);

            output update(const command& command, const feedback& feedback);

        private:
            cfg::chassis_params config_;
        };
    } // namespace chassis

    namespace remote
    {
        struct input
        {
            remotes::reading value{};
            bool online = false;
            // Increment only on decoded frames, not on reads of the cached value.
            uint32_t sequence = 0;
            uint32_t received_ms = 0;
        };

        struct command
        {
            bool armed = false;
            gimbal::command gimbal{};
            shooter::command shooter{};
            chassis::request chassis{};
            // Cumulative events survive latest-value delivery between different task rates.
            float mouse_yaw = 0.0f;
            float mouse_pitch = 0.0f;
            uint32_t shots = 0;
            uint32_t session = 0;
            uint32_t received_ms = 0;
        };

        class controller
        {
        public:
            explicit controller(const cfg::remote_params& config);

            // Input consumes every decoded frame before advancing the control cycle once.
            void on_frame(const input& input);
            command update(const input& input, float dt_s);
            void reset(const input& input);

        private:
            enum class shoot_mode : uint8_t
            {
                off,
                warm,
                automatic,
            };

            void clear_session();

            cfg::remote_params config_;
            remotes::reading previous_{};
            uint32_t sequence_ = 0;
            bool online_ = false;
            bool armed_ = false;
            shoot_mode shoot_mode_ = shoot_mode::off;
            uint32_t fn2_pressed_ms_ = 0;
            bool fn2_pending_ = false;
            bool autoaim_ = false;
            bool fold_requested_ = false;
            bool spin_enabled_ = false;
            bool turn_requested_ = false;
            bool aim_rune_ = false;
            bool high_frequency_ = true;
            bool wheel_ready_ = false;
            uint32_t shots_ = 0;
            float mouse_yaw_ = 0.0f;
            float mouse_pitch_ = 0.0f;
            uint32_t session_ = 0;
            float keyboard_vx_ = 0.0f;
            float keyboard_vy_ = 0.0f;
        };
    } // namespace remote

    // Motor adapters publish these snapshots after updating device health in thread context.
    struct gimbal_sample
    {
        uint32_t received_ms = 0;
        gimbal::feedback gimbal{};
        motor_feedback fric_left{};
        motor_feedback fric_right{};
        motor_feedback trigger{};
    };

    struct chassis_sample
    {
        uint32_t received_ms = 0;
        chassis::feedback chassis{};
    };

    // TaskInput supplies shared inputs. Each control task fills local motors and timing.
    struct gimbal_input
    {
        uint32_t now_ms = 0;
        float dt_s = 0.0f;
        uint32_t received_ms = 0; // motor snapshot acquisition time
        remote::command remote{};
        imu::attitude::state attitude{};
        vision::target vision{};
        vision::feedback vision_feedback{};
        gimbal::feedback gimbal{};
        shooter::feedback shooter{};
    };

    struct gimbal_output
    {
        gimbal::output gimbal{};
        shooter::output shooter{};
        gimbal::status aim{};
        bool fold_requested = false;
    };

    struct chassis_input
    {
        uint32_t now_ms = 0;
        float dt_s = 0.0f;
        uint32_t received_ms = 0; // wheel snapshot acquisition time
        remote::command remote{};
        chassis::feedback chassis{};
        motor_feedback yaw{};
        uint32_t yaw_received_ms = 0; // yaw motor snapshot acquisition time
        imu::attitude::state attitude{}; // gimbal IMU snapshot for follow velocity feedforward
    };

    class gimbal_control
    {
    public:
        // The task owns the gimbal and its axes for the lifetime of this controller.
        gimbal_control(gimbal::controller& gimbal, const cfg::control_params& config);

        gimbal_output update(const gimbal_input& input);
        void reset(const gimbal_input& input);

    private:
        gimbal::controller& gimbal_;
        shooter::controller shooter_;
        cfg::control_params config_;
        uint32_t session_ = 0;
        uint32_t shots_ = 0;
        float mouse_yaw_ = 0.0f;
        float mouse_pitch_ = 0.0f;
        bool active_ = false;
    };

    class chassis_control
    {
    public:
        explicit chassis_control(const cfg::control_params& config);
        chassis::output update(const chassis_input& input);

    private:
        chassis::controller chassis_;
        cfg::control_params config_;
    };

    // Single writers: motor adapters, TaskInput, then each control task.
    // msg copies under a mutex; no controller instance or motor object is shared by tasks.
    inline msg::topic<gimbal_sample> gimbal_feedback;
    inline msg::topic<chassis_sample> chassis_feedback;
    inline msg::topic<gimbal_input> gimbal_inputs;
    inline msg::topic<chassis_input> chassis_inputs;
    inline msg::topic<gimbal_output> gimbal_outputs;
    inline msg::topic<chassis::output> chassis_outputs;
} // namespace robot
