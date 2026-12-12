#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// ROS2:

#include <algorithm>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <tf2/convert.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>

#include <cmath>
#include <limits>
#include <optional>
#include <mutex>

#include <eigen3/Eigen/Geometry>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/math.hpp>
#include <iii_drone_core/utils/atomic.hpp>

#include <iii_drone_core/control/combined_drone_awareness_handler.hpp>

#include <iii_drone_core/control/maneuver/maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/maneuver.hpp>
#include <iii_drone_core/control/maneuver/maneuver_types.hpp>

#include <iii_drone_core/control/maneuver/hover_on_cable_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/cable_landing_latch_deadline.hpp>
#include <iii_drone_core/control/maneuver/cable_hold_check.hpp>
#include <iii_drone_core/control/maneuver/cable_push_profile.hpp>
#include <iii_drone_core/control/maneuver/cable_landing_latch_sequence.hpp>
#include <iii_drone_core/control/maneuver/maneuver_reference_safety_guard.hpp>

#include <iii_drone_core/adapters/state_adapter.hpp>
#include <iii_drone_core/adapters/reference_trajectory_adapter.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/action/cable_landing.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace maneuver {

    namespace detail {

        /**
         * @brief Captures the aligned cable-axis heading once in world yaw.
         *
         * A cable axis is equivalent under a pi rotation. The captured
         * equivalent is selected nearest the vehicle's current heading, then
         * remains fixed while live perception updates the cable position.
         */
        class CableLandingHeadingLock {
        public:
            bool capture(double candidate_yaw, double vehicle_yaw) {
                if (locked_) {
                    return true;
                }
                if (!std::isfinite(candidate_yaw) || !std::isfinite(vehicle_yaw)) {
                    return false;
                }

                double heading = std::atan2(std::sin(candidate_yaw), std::cos(candidate_yaw));
                const double relative_yaw = std::atan2(
                    std::sin(heading - vehicle_yaw),
                    std::cos(heading - vehicle_yaw)
                );
                constexpr double pi = 3.14159265358979323846;
                if (std::abs(relative_yaw) > pi / 2.0) {
                    heading = std::atan2(std::sin(heading + pi), std::cos(heading + pi));
                }

                direction_world_ = iii_drone::types::vector_t(
                    std::cos(heading),
                    std::sin(heading),
                    0.0
                );
                locked_ = true;
                return true;
            }

            void reset() {
                locked_ = false;
                direction_world_ = iii_drone::types::vector_t::UnitX();
            }

            bool locked() const { return locked_; }

            const iii_drone::types::vector_t & directionWorld() const {
                return direction_world_;
            }

            double yawWorld() const {
                return std::atan2(direction_world_(1), direction_world_(0));
            }

        private:
            bool locked_ = false;
            iii_drone::types::vector_t direction_world_ = iii_drone::types::vector_t::UnitX();
        };

        /**
         * @brief Whether a conductor estimate at target_point_gripper (cable
         * gripper frame, z up) has reached the height below which the sensor
         * can no longer see it.
         */
        inline bool ConductorEstimateShouldFreeze(
            const iii_drone::types::vector_t & target_point_gripper,
            double freeze_z
        ) {
            return std::isfinite(target_point_gripper(2)) && target_point_gripper(2) <= freeze_z;
        }

        /**
         * @brief Whether the vehicle is too far above the landing target
         * (z_distance = vehicle z - target z) for the approach. Once the latch
         * phase has begun (contact: the gripper at capture height) the push
         * rises against the conductor by design, up to the push's contact
         * allowance (0.15 m), and the latch phase bounds that rise itself
         * (CablePushRiseGuard, push timeout, ramp-down to hover): this bound
         * no longer applies. W7 2026-12-10: the push rose 0.105 m above the
         * target before the Gazebo latch caught and the approach bound failed
         * the landing in the middle of the push, without its ramp-down.
         */
        inline bool AboveTargetBoundViolated(double z_distance, double max_above_m, bool latch_phase_started) {
            return !latch_phase_started && z_distance > max_above_m;
        }

        /** Fraction of the V-gate opening at which the line PID stops ascending. */
        constexpr double kAscentHoldGateFraction = 0.7;

        /**
         * @brief The cross error above which the line PID holds its ascent:
         * a margin inside the V-gate opening at the current height, so the
         * vehicle re-centres before the gate safety check (which allows the
         * full opening) fails the landing.
         */
        inline double AscentHoldCrossErrorThreshold(double gate_opening_half_width) {
            return std::max(0.0, kAscentHoldGateFraction * gate_opening_half_width);
        }

        /**
         * @brief Whether to keep steering to the last estimate of the locked
         * conductor instead of a new one: near the conductor, an estimate of a
         * line the sensor no longer sees is mapper extrapolation that jumps by
         * centimetres as the sensor passes it.
         */
        inline bool HoldLastSeenConductor(bool near_conductor, bool has_last_estimate, bool target_in_view) {
            return near_conductor && has_last_estimate && !target_in_view;
        }

        /**
         * @brief Whether the conductor estimate is frozen for the rest of the
         * approach: once the sensor has lost the conductor near it, it stays
         * frozen. Near the conductor the sensor is below its useful range, so a
         * later "in view" sample there is a spurious close-range detection with
         * a jumped position (HIL soak run 20: back in view for 50 ms, 8 cm off;
         * the V gate then failed a conductor the gripper had captured).
         */
        /**
         * @brief Gripper height at which the V gate's width is evaluated. Once
         * the conductor estimate is frozen, the gate keeps the width it had
         * where the estimate froze: below that the estimate (good to a few
         * cm near the sensor's minimum range) cannot give the precision the
         * narrowing gate demands while the gripper's slot centres the
         * conductor (HIL soak run 22: frozen 2.8 cm off a captured, centred
         * conductor, the gate narrowed to 4.6 cm and failed the landing).
         */
        inline double VGateHeight(double target_z, bool frozen, double freeze_z, double fallback_z) {
            if (!frozen) {
                return target_z;
            }
            return std::max(target_z, std::isfinite(freeze_z) ? freeze_z : fallback_z);
        }

        inline bool FreezeConductorEstimateOnLossOfView(
            bool already_frozen,
            bool near_conductor,
            bool has_last_estimate,
            bool target_in_view
        ) {
            return already_frozen || HoldLastSeenConductor(near_conductor, has_last_estimate, target_in_view);
        }

        /**
         * @brief The cross-track error left for the position reference: the
         * vehicle's gripper error (target relative to the gripper along
         * cross_axis_world) minus how far the reference already leads the
         * vehicle along that axis. Zero once the reference is on the line.
         */
        inline double ReferenceCrossError(
            double vehicle_cross_error,
            const iii_drone::types::point_t & vehicle_position_world,
            const iii_drone::types::point_t & reference_position_world,
            const iii_drone::types::vector_t & cross_axis_world
        ) {
            iii_drone::types::vector_t lead = reference_position_world - vehicle_position_world;
            lead(2) = 0.0;
            return vehicle_cross_error - lead.dot(cross_axis_world);
        }

        /**
         * @brief Yaw of a cable target's axis about the cable gripper's z axis,
         * folded to [-pi/2, pi/2] (a cable axis is equivalent under a pi turn).
         *
         * q_gripper_target is the target orientation expressed in the cable
         * gripper frame, (w, x, y, z), any sign or scale. The target's x axis
         * (the conductor) is projected onto the gripper's x-y plane. Only this
         * yaw is meaningful: TargetProvider builds a level target from the
         * drone-to-gripper transform, so a gripper mount tilt remains in the
         * target by design and must not reject it (a tilt changes the folded
         * yaw only to second order). Returns NaN for a zero, non-finite or
         * vertical target axis.
         */
        inline double CableTargetAxisYawInGripper(const iii_drone::types::quaternion_t & q_gripper_target) {
            const Eigen::Vector4d q = q_gripper_target.cast<double>();
            const double norm = q.norm();
            if (!q.allFinite() || !(norm > 1e-6)) {
                return std::numeric_limits<double>::quiet_NaN();
            }
            const Eigen::Quaterniond rotation(q(0) / norm, q(1) / norm, q(2) / norm, q(3) / norm);
            const Eigen::Vector3d axis = rotation.toRotationMatrix().col(0);
            if (std::hypot(axis(0), axis(1)) < 1e-6) {
                return std::numeric_limits<double>::quiet_NaN();
            }
            constexpr double pi = 3.14159265358979323846;
            double yaw = std::atan2(axis(1), axis(0));
            if (yaw > pi / 2.0) {
                yaw -= pi;
            } else if (yaw < -pi / 2.0) {
                yaw += pi;
            }
            return yaw;
        }

        /**
         * @brief Whether the active cable target places the gripper along the
         * conductor: its axis yaw in the gripper frame is finite and within
         * tolerance_rad of the gripper's axis (modulo pi).
         */
        inline bool CableTargetAlignedWithGripper(
            const iii_drone::types::quaternion_t & q_gripper_target,
            double tolerance_rad,
            double * axis_yaw_rad = nullptr
        ) {
            const double yaw = CableTargetAxisYawInGripper(q_gripper_target);
            if (axis_yaw_rad != nullptr) {
                *axis_yaw_rad = yaw;
            }
            return std::isfinite(yaw) && std::isfinite(tolerance_rad) && std::abs(yaw) <= tolerance_rad;
        }

        /**
         * @brief Whether the latch phase alone decides the landing: in the
         * hold check (or passed), or pushing after the board confirmed the
         * latch. Then the target's visibility and the approach's geometric
         * safety margins no longer fail it (the conductor sits in the gripper,
         * out of the sensor's view); the board state and the sink do, through
         * the pre-failure CLOSED re-check.
         */
        inline bool LatchPhaseDecidesTheLanding(bool in_hold_check_or_passed, bool pushing_with_confirmed_latch) {
            return in_hold_check_or_passed || pushing_with_confirmed_latch;
        }

    }  // namespace detail

    /**
     * @brief Class for serving cable landing.     
     */
    class CableLandingManeuverServer : public ManeuverServer {
        using CableLanding = iii_drone_interfaces::action::CableLanding;
        using GoalHandleCableLanding = rclcpp_action::ServerGoalHandle<CableLanding>;
    public:
        /**
         * @brief Constructor.
         * 
         * @param node Node pointer
         * @param combined_drone_awareness_handler Combined drone awareness handler pointer
         * @param action_name Action name
         * @param wait_for_execute_poll_ms Wait for execute poll milliseconds
         * @param evaluate_done_poll_ms Evaluate done poll milliseconds
         * @param cable_landing_maneuver_server_parameters Cable landing maneuver server parameters
         */
        CableLandingManeuverServer(
            rclcpp_lifecycle::LifecycleNode * node,
            CombinedDroneAwarenessHandler::SharedPtr combined_drone_awareness_handler,
            const std::string & action_name,
            unsigned int wait_for_execute_poll_ms,
            unsigned int evaluate_done_poll_ms,
            iii_drone::configuration::Configuration::SharedPtr cable_landing_maneuver_server_parameters
        );

        /**
         * @brief Whether the maneuver can be executed.
         * 
         * @param maneuver The maneuver.
         * @param drone_awareness The drone awareness.
         * 
         * @return bool Whether the maneuver can be executed.
         */
        bool CanExecuteManeuver(
            const Maneuver & maneuver,
            const iii_drone::adapters::CombinedDroneAwarenessAdapter & drone_awareness
        ) const override;

        /**
         * @brief Expected awareness after execution.
         * 
         * @param maneuver The maneuver.
         * 
         * @return The expected awareness after execution.
         */
        iii_drone::adapters::CombinedDroneAwarenessAdapter ExpectedAwarenessAfterExecution(const Maneuver & maneuver) override;

    private:
        /**
         * @brief The maneuver type (MANEUVER_TYPE_cable_landing)
         * 
         * @return The maneuver type.
         */
        maneuver_type_t maneuver_type() const override;

        /**
         * @brief Starts the execution of the maneuver.
         * 
         * @param maneuver The maneuver.
         * 
         * @return void
         */
        void startExecution(Maneuver & maneuver) override;
        Reference initializationReference(const State & state) const override;

        /**
         * @brief Whether the maneuver can be canceled, always returns true.
         * 
         * @return bool Whether the maneuver can be canceled.
         */
        bool canCancel() override;

        /**
         * @brief Compute the reference.
         * 
         * @param state The current state.
         * 
         * @return The reference.
         */
        iii_drone::control::Reference computeReference(const iii_drone::control::State & state) override;

        /** Abort the landing after a reference-loss stop so the BT can re-approach. */
        ReferenceStreamRecoveryDisposition referenceLossRecoveryDisposition(
            const State & stopped_state,
            std::string & reason
        ) override;

        /**
         * @brief Whether the maneuver has succeeded, returns true if the drone is within the position tolerance.
         * 
         * @param maneuver The maneuver.
         * 
         * @return bool Whether the maneuver has succeeded.
         */
        bool hasSucceeded(Maneuver & maneuver) override;

        /**
         * @brief Whether the maneuver has failed.
         * 
         * @param maneuver The maneuver.
         * 
         * @return bool Whether the maneuver has failed.
         */
        bool hasFailed(Maneuver & maneuver) override;

        /**
         * @brief Get the feedback.
         * 
         * @param maneuver The maneuver.
         * 
         * @return The feedback.
         */
        std::shared_ptr<void> getFeedback(Maneuver & maneuver) override;

        /**
         * @brief Publishes the result and finalizes the maneuver according to the maneuver result type.
         * 
         * @param maneuver The maneuver.
         * @param maneuver_result_type The maneuver result type.
         * 
         * @return void
         */
        void publishResultAndFinalize(
            Maneuver & maneuver,
            maneuver_result_type_t maneuver_result_type
        ) override;

        /**
         * @brief Registers the hover reference callback on success.
         * 
         * @param maneuver The maneuver.
         * 
         * @return void
         */
        void registerReferenceCallbackOnSuccess(const Maneuver & maneuver) override;

        /**
         * @brief The cable landing maneuver server parameters shared pointer.
         */
        iii_drone::configuration::Configuration::SharedPtr configuration_;

        /**
         * @brief The target adapter.
         */
        iii_drone::utils::Atomic<iii_drone::adapters::TargetAdapter> target_adapter_;

        /**
         * @brief Flag for first iteration.
         */
        iii_drone::utils::Atomic<bool> first_iteration_ = true;
        std::optional<Reference> object_transition_start_reference_;

        /**
         * @brief Has failed flag.
         */
        iii_drone::utils::Atomic<bool> has_failed_ = false;

        struct PidState {
            double integral = 0.0;
            double previous_error = 0.0;
            bool has_previous_error = false;
        };

        bool line_pid_initialized_ = false;
        rclcpp::Time line_pid_last_stamp_;
        iii_drone::types::point_t line_pid_anchor_point_world_ = iii_drone::types::point_t::Zero();
        iii_drone::types::point_t line_pid_position_reference_world_ = iii_drone::types::point_t::Zero();
        detail::CableLandingHeadingLock line_pid_heading_lock_;
        bool line_pid_target_lock_initialized_ = false;
        bool line_pid_has_last_cable_pose_ = false;
        iii_drone::types::pose_t line_pid_last_cable_pose_world_;
        // The locked pose may seed only the retry of an aborted execution;
        // a successful or canceled landing leaves it for its own callbacks.
        iii_drone::utils::Atomic<bool> line_pid_lock_retry_eligible_ = false;
        iii_drone::utils::Atomic<bool> line_pid_lock_owned_by_execution_ = false;
        PidState line_pid_along_pid_;
        PidState line_pid_cross_pid_;
        PidState line_pid_yaw_pid_;
        mutable bool gripper_v_gate_violation_active_ = false;
        // Set once the conductor estimate reached the gripper; see
        // conductorEstimateFrozen().
        bool conductor_estimate_frozen_ = false;
        // Gripper-frame height of the conductor estimate when it froze.
        double conductor_freeze_z_gripper_ = std::numeric_limits<double>::quiet_NaN();
        // Bounds the landing until the gripper reports a fresh latched CLOSED
        // (see CableLandingLatchDeadline).
        mutable std::mutex latch_deadline_mutex_;
        CableLandingLatchDeadline latch_deadline_;
        bool latch_deadline_failure_logged_ = false;
        mutable rclcpp::Time gripper_v_gate_violation_started_;

        /**
         * @brief The landing's end (with use_gripper_status_condition; the
         * cable landing rework agreed 2026-12-11):
         * - kApproach: the line PID ascends to the conductor, never slower
         *   than cable_landing_stall_min_commanded_ascent;
         * - kPush: contact (any fresh CLOSED frame, the gripper at capture
         *   height, or the climb stalled near the conductor): a bounded
         *   upward push (cable_push_thrust_over_hover x the measured hover
         *   thrust, capped at cable_push_max_thrust). On a latch (the first
         *   CLOSED, or the CLOSED window when enabled) it keeps pushing for
         *   cable_latch_min_push_s after the first CLOSED (CableLatchPush);
         * - kHoldCheck: ramped down to hover, CableHoldCheck: a staged thrust
         *   reduction below hover, the conductor must carry the aircraft and
         *   the gripper stay CLOSED;
         * - kPassed: the landing succeeds while the latch stays confirmed;
         * - kFailed: the pre-failure re-check (CableHoldCheckReentries) found
         *   the gripper not CLOSED, or the re-entries are used up: hold
         *   position on the vehicle's own thrust (the push ramped down first)
         *   and fail the landing. Never a Land.
         */
        enum class LatchPhase { kApproach, kPush, kHoldCheck, kPassed, kFailed };

        /**
         * @brief Every landing, push, rise-guard, stall, latch and hold-check
         * parameter the landing's end uses, read at the start of each landing
         * (startExecution) and kept for that landing.
         */
        struct LandingParams {
            double capture_z = 0.03;
            CableLandingStall::Config stall;
            double push_thrust_over_hover = 1.3;
            double push_max_thrust = 0.95;
            CablePushProfile::Limits push_limits;
            CablePushRiseGuard::Limits rise_guard;
            double latch_push_timeout_s = 6.0;
            double latch_min_push_s = 2.0;
            CableHoldCheck::Config hold_check;
            int hold_check_max_reentries = 2;
            /** The latch rule at the landing's start (the push's confirmation grace). */
            LatchCriteria latch_criteria;
            /**
             * The fastest acceleration ramp the mission executor's reference
             * continuity envelope admits at its setpoint period
             * (ReferenceContinuityRamp): the ramps down from the push (to the
             * hold check, after a failure) use it, and the push ramps up at
             * no more than it (cable_push_jerk is capped by it).
             */
            double continuity_ramp_jerk_m_s3 = 1.0;
        };
        LandingParams readLandingParams() const;
        /** The parameters of the current landing (a copy). */
        LandingParams landingParams() const;

        /** Starts the hold check (the push ramped down from from_acceleration first). */
        Reference startHoldCheck(const State & state, std::chrono::steady_clock::time_point now,
            double from_acceleration, const std::string & cause);
        /**
         * @brief A failure of the push or the hold check: re-enters the hold
         * check if the gripper still reports CLOSED (at most
         * cable_hold_check_max_reentries times), otherwise fails the landing.
         */
        Reference recheckOrFail(const State & state, std::chrono::steady_clock::time_point now,
            double from_acceleration, const std::string & reason);

        /** The approach reference (the line PID). */
        Reference computeApproachReference(const State & state);

        /** Advances the latch phases and returns the reference; latch_phase_mutex_ held. */
        Reference latchPhaseReference(const State & state, const Reference & approach_reference,
            std::chrono::steady_clock::time_point now);

        /** Contact with the conductor during the approach; latch_phase_mutex_ held. */
        bool contactDetected(const State & state, const Reference & approach_reference,
            std::chrono::steady_clock::time_point now);

        void startLatchPush(const State & state, std::chrono::steady_clock::time_point now,
            const char * cause);
        /** The acceleration the latch phase commanded last (NaN when none). */
        double latchPhaseAcceleration() const;
        Reference latchPushReference(const State & state, std::chrono::steady_clock::time_point now);
        Reference holdCheckReference(const State & state, std::chrono::steady_clock::time_point now);
        void failLatchPhase(const State & state, const std::string & reason);
        /** The failed latch phase's reference: the push ramped down, then the position hold. */
        Reference failureReference(const State & state, std::chrono::steady_clock::time_point now);

        mutable std::mutex latch_phase_mutex_;
        LatchPhase latch_phase_ = LatchPhase::kApproach;
        std::optional<CablePushProfile> latch_push_;
        CablePushRiseGuard latch_push_rise_guard_;
        CableLatchPush latch_push_sequence_;
        CableHoldCheckReentries hold_check_reentries_;
        std::chrono::steady_clock::time_point latch_push_started_at_{};
        CableLandingStall latch_stall_;
        CableHoldCheck hold_check_;
        // The acceleration the push commanded last, the ramp from it to the
        // hold check's thrust targets, and whether the hold check waits for
        // the ramp (it starts once the push is ramped down to hover).
        double latch_push_acceleration_ = std::nan("");
        CableHoldCheck::AccelerationRamp hold_check_ramp_;
        bool hold_check_settling_ = false;
        std::chrono::steady_clock::time_point hold_check_settling_since_{};
        // How long the ramp down to hover may take before the hold check
        // gives up (from the push acceleration and the ramp rate).
        double hold_check_settling_timeout_s_ = 3.0;
        std::string latch_phase_failure_;
        bool latch_phase_failure_logged_ = false;
        bool latch_phase_success_logged_ = false;
        Reference latch_failure_hold_;
        // A failed push is ramped down to hover before the position hold:
        // a step from the push acceleration violated the mission's reference
        // continuity envelope and its bounded recovery refused the takeoff
        // retry (SIM 2026-12-10). The maneuver fails once the ramp is done.
        CableHoldCheck::AccelerationRamp latch_failure_ramp_;
        bool latch_failure_ramping_ = false;
        std::chrono::steady_clock::time_point latch_failure_ramp_started_{};
        // How long hasFailed waits for that ramp (from the push acceleration
        // and the ramp rate), in case no reference is computed any more.
        double latch_failure_ramp_timeout_s_ = 2.0;
        // The hover thrust measured in free flight before this landing.
        std::optional<double> landing_hover_thrust_;
        mutable std::mutex landing_params_mutex_;
        // Read at the start of each landing (startExecution), kept for it.
        LandingParams landing_params_;

        /**
         * @brief Get updated target reference. 
         * Sets the has_failed flag if the target is not visible.
         * 
         * @param state The state.
         * @param compute Whether to compute the reference or return the last computed one, default false.
         * 
         * @return Updated target reference.
         */
        iii_drone::control::Reference getUpdatedTargetReference(
            const iii_drone::control::State & state,
            bool compute = false
        );

        iii_drone::control::Reference computeLinePidReference(
            const iii_drone::control::State & state
        );

        bool getGripperPositionInWorld(
            iii_drone::types::point_t & gripper_position_world
        ) const;

        bool nearLockedConductor() const;

        /** Whether perception currently sees the target line (true if unknown). */
        bool targetLineInView();

        bool getStableCablePose(
            iii_drone::types::pose_t & cable_pose_world
        );

        bool isCablePoseConsistentWithLock(
            const iii_drone::types::point_t & cable_position_world,
            double & orthogonal_distance
        ) const;

        double computePidOutput(
            PidState & pid_state,
            double error,
            double dt,
            double kp,
            double ki,
            double kd,
            double integral_limit,
            double output_limit
        ) const;

        /**
         * @brief Whether the drone is within the safety zone where the safety margins apply.
         * 
         * @param state The state.
         * @param target_reference The target reference.
         * 
         * @return bool Whether the drone is within the safety zone.
         */
        bool isWithinSafetyZone(
            const iii_drone::control::State & state,
            const iii_drone::control::Reference & target_reference
        ) const;

        /**
         * @brief Whether the drone is within the safety margins.
         * 
         * @param state The state.
         * @param target_reference The target reference.
         * @param latch_phase_started From contact on the latch phase bounds the
         * vertical rise itself (detail::AboveTargetBoundViolated).
         * 
         * @return bool Whether the drone is within the safety margins.
         */
        bool isWithinSafetyMargins(
            const iii_drone::control::State & state,
            const iii_drone::control::Reference & target_reference,
            bool latch_phase_started = false
        ) const;

        /**
         * @brief Gets the active target conductor point in the cable gripper frame.
         *
         * @param target_point_gripper Target point in the cable gripper frame.
         *
         * @return bool Whether the target point could be computed.
         */
        bool getTargetPointInCableGripperFrame(
            iii_drone::types::vector_t & target_point_gripper
        ) const;

        /**
         * @brief Checks whether the active target conductor is inside the tuned gripper V gate.
         *
         * The gate is evaluated in the cable gripper YZ plane. X is ignored because it is
         * aligned with the conductor.
         *
         * @param target_point_gripper Target point in the cable gripper frame.
         *
         * @return bool Whether the target point is inside the gate.
         */
        bool isTargetWithinGripperVGate(
            const iii_drone::types::vector_t & target_point_gripper
        ) const;

        /**
         * @brief Whether the landing steers to a frozen conductor estimate.
         * Latches (per execution) once the estimate is at or below
         * cable_landing_gripper_capture_z in the gripper frame: from there the
         * sensor, offset from the gripper, no longer sees the conductor and its
         * estimate jumps by several centimetres, while the conductor does not
         * move. The last estimate before that point is kept.
         */
        bool conductorEstimateFrozen();

        /**
         * @brief The conductor height (gripper frame) at which to evaluate
         * the V gate: the target height, but not below the freeze height once
         * the estimate is frozen.
         */
        double gateHeight(double target_z_gripper) const;

    };

} // namespace maneuver
} // namespace control
} // namespace iii_drone
