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
#include <cstdio>
#include <limits>
#include <optional>
#include <mutex>
#include <string>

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

        /**
         * @brief The horizontal velocity across the conductor (world frame,
         * cable_yaw the conductor's world yaw): the vehicle's world velocity
         * without its vertical and along-conductor parts.
         */
        inline double PerpendicularVelocity(const iii_drone::types::vector_t & velocity_world, double cable_yaw) {
            const double cx = std::cos(cable_yaw);
            const double cy = std::sin(cable_yaw);
            return std::abs(-static_cast<double>(velocity_world(0)) * cy + static_cast<double>(velocity_world(1)) * cx);
        }

        /** The approach's limits on the vehicle's motion near the conductor. */
        struct ApproachMotionLimits {
            double max_perpendicular_velocity = 0.5;
            double max_yaw_error = 0.314159265;
            double max_yaw_rate = 1.570796327;
        };

        enum class ApproachMotionViolation { kNone, kPerpendicularVelocity, kYawError, kYawRate };

        /**
         * @brief Which of the approach's motion margins the vehicle violates
         * near the conductor: the velocity across the conductor, the yaw error
         * to the conductor's axis and the yaw rate. They judge the approach
         * only: they keep the gripper from meeting the conductor sideways or
         * twisted. From contact on (the latch phase: the gripper at capture
         * height, the climb stalled, or a CLOSED frame) the vehicle's motion
         * is the contact's: the gripper's V centres the conductor, and once
         * the gripper has latched the aircraft swings on the conductor while
         * the push presses up. The board reports the latch about once a
         * second, so Core learns of it 0.1 to 1 s after the fact (soak-4b
         * cycle 105, S018: latched 0.25 s after contact, the swing reached
         * 0.50 m/s across the conductor 0.36 s later and failed the landing
         * 0.24 s before the CLOSED frame arrived; 402 SIM landings: at most
         * 0.042 m/s before the latch, up to 0.57 m/s between the latch and
         * its first CLOSED frame). The V gate (the conductor inside the
         * gripper), the rise guard, the push timeout and the CLOSED re-check
         * bound the push instead.
         */
        inline ApproachMotionViolation ApproachMotionMarginViolated(
            double perpendicular_velocity,
            double yaw_error,
            double yaw_rate,
            const ApproachMotionLimits & limits,
            bool latch_phase_started
        ) {
            if (latch_phase_started) {
                return ApproachMotionViolation::kNone;
            }
            if (perpendicular_velocity > limits.max_perpendicular_velocity) {
                return ApproachMotionViolation::kPerpendicularVelocity;
            }
            if (std::abs(yaw_error) > limits.max_yaw_error) {
                return ApproachMotionViolation::kYawError;
            }
            if (std::abs(yaw_rate) > limits.max_yaw_rate) {
                return ApproachMotionViolation::kYawRate;
            }
            return ApproachMotionViolation::kNone;
        }

        /**
         * @brief How far a new conductor estimate moved from the previous one
         * across the conductor (along it a line's point is arbitrary):
         * delta's part orthogonal to direction, or its full length when the
         * direction is unknown.
         */
        inline double ConductorEstimateJump(
            const iii_drone::types::vector_t & delta,
            const iii_drone::types::vector_t & direction
        ) {
            const Eigen::Vector3d d = delta.cast<double>();
            Eigen::Vector3d axis = direction.cast<double>();
            if (!d.allFinite()) {
                return std::numeric_limits<double>::quiet_NaN();
            }
            if (!axis.allFinite() || axis.norm() < 1e-6) {
                return d.norm();
            }
            axis.normalize();
            return (d - d.dot(axis) * axis).norm();
        }

        /**
         * @brief What a safety-margin failure line states about the landing:
         * its phase, the conductor estimate it steers to and the reference,
         * so the cause is clear from the flight record alone (a jump in the
         * estimate, a reference kink, or the contact's own motion).
         */
        struct LandingContext {
            /** From contact on (the latch phase). */
            bool contact = false;
            double since_contact_s = std::numeric_limits<double>::quiet_NaN();
            std::string contact_cause;
            /** The latch phase confirmed the latch (a CLOSED frame). */
            bool latch_confirmed = false;
            /** The board's state as the gripper evidence describes it. */
            std::string board;
            /** A conductor estimate exists; frozen once out of the sensor's view at the gripper. */
            bool estimate_known = false;
            bool estimate_frozen = false;
            double estimate_age_s = std::numeric_limits<double>::quiet_NaN();
            double frozen_for_s = std::numeric_limits<double>::quiet_NaN();
            double estimate_last_jump_m = std::numeric_limits<double>::quiet_NaN();
            double estimate_largest_jump_m = std::numeric_limits<double>::quiet_NaN();
            /** The approach's last horizontal + vertical reference velocity (world). */
            iii_drone::types::vector_t reference_velocity = iii_drone::types::vector_t::Constant(
                std::numeric_limits<float>::quiet_NaN());
            /** The push's vertical acceleration reference (from contact on). */
            double reference_acceleration_z = std::numeric_limits<double>::quiet_NaN();
        };

        inline std::string DescribeLandingContext(const LandingContext & context) {
            char text[768];
            std::string phase;
            if (!context.contact) {
                phase = "phase approach";
            } else {
                std::snprintf(text, sizeof(text), "phase push, %.2f s after contact (%s), %s",
                    context.since_contact_s, context.contact_cause.c_str(),
                    context.latch_confirmed ? "latch confirmed" : "no latch confirmed yet");
                phase = text;
            }
            if (!context.board.empty()) {
                phase += "; board " + context.board;
            }
            std::string estimate;
            if (!context.estimate_known) {
                estimate = "conductor estimate none";
            } else {
                std::snprintf(text, sizeof(text),
                    "conductor estimate %s, updated %.2f s ago, last update moved it %.3f m across the conductor "
                    "(largest %.3f m this landing)",
                    context.estimate_frozen ? "frozen" : "live", context.estimate_age_s,
                    context.estimate_last_jump_m, context.estimate_largest_jump_m);
                estimate = text;
                if (context.estimate_frozen) {
                    std::snprintf(text, sizeof(text), ", frozen %.2f s ago", context.frozen_for_s);
                    estimate += text;
                }
            }
            std::string reference;
            if (context.contact) {
                std::snprintf(text, sizeof(text),
                    "reference: horizontal velocity 0, vertical acceleration %.2f m/s^2",
                    context.reference_acceleration_z);
            } else {
                std::snprintf(text, sizeof(text), "reference velocity [%.3f, %.3f, %.3f] m/s",
                    context.reference_velocity(0), context.reference_velocity(1), context.reference_velocity(2));
            }
            reference = text;
            return phase + "; " + estimate + "; " + reference;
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

        /**
         * How long the pre-failure CLOSED re-check waits for a board frame
         * received after contact (1.5 board periods; the board reports at
         * 1 Hz), holding the push ramped down to hover meanwhile.
         */
        constexpr double kRecheckFreshFrameWaitS = 1.5;

        /**
         * @brief Whether the pre-failure CLOSED re-check must wait for the
         * board's next frame before it judges the gripper: no frame has
         * arrived since contact and the last one is not a fresh CLOSED. That
         * frame predates contact and says nothing about a latch since: the
         * gripper latches 0.1 to 1.2 s after contact and the board reports it
         * up to a period later (soak-4b S018: latched 0.25 s after contact,
         * CLOSED reported 0.85 s after contact).
         */
        inline bool RecheckAwaitsFreshFrame(bool frame_since_contact, bool last_frame_closed_fresh) {
            return !frame_since_contact && !last_frame_closed_fresh;
        }

        enum class RecheckWait { kWait, kDecide, kBoardSilent };

        /**
         * @brief The waiting re-check: decide once a frame has arrived since
         * contact; after wait_s without one the board is silent and the
         * gripper is not known to be CLOSED (the landing fails, never Lands).
         */
        inline RecheckWait RecheckWaitDecision(bool frame_since_contact, double waited_s, double wait_s) {
            if (frame_since_contact) return RecheckWait::kDecide;
            if (waited_s >= wait_s) return RecheckWait::kBoardSilent;
            return RecheckWait::kWait;
        }

        enum class LandingFailureRoute { kFailNow, kRoute, kAlreadyHandled };

        /**
         * @brief Where a failure the maneuver's checks find (hasFailed: the
         * V gate and the other safety margins, the target lost, the gripper
         * no longer commanded CLOSE) goes. In the approach the landing fails
         * at once. From contact on it goes through the latch phase's own
         * failure path: the push ramped down to hover and the pre-failure
         * CLOSED re-check (rework E), never a direct failure with the push
         * still commanded (it then cut from up to 1.3 x hover thrust to the
         * position hold). A re-check already under way handles it. A routed
         * failure the reference loop has not taken up within
         * pending_limit_s fails at once (no reference is computed any more).
         */
        inline LandingFailureRoute RouteLandingFailure(
            bool latch_phase_started,
            bool recheck_under_way,
            double pending_s,
            double pending_limit_s
        ) {
            if (!latch_phase_started) return LandingFailureRoute::kFailNow;
            if (recheck_under_way) return LandingFailureRoute::kAlreadyHandled;
            if (pending_s > pending_limit_s) return LandingFailureRoute::kFailNow;
            return LandingFailureRoute::kRoute;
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
        enum class LatchPhase { kApproach, kPush, kRecheckWait, kHoldCheck, kPassed, kFailed };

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
        /** The re-check's decision itself (recheckOrFail once a fresh frame is in, or none came). */
        Reference decideRecheck(const State & state, std::chrono::steady_clock::time_point now,
            double from_acceleration, const std::string & reason, const std::string & code);
        /** kRecheckWait: the push ramped down to hover while the re-check waits for a board frame. */
        Reference recheckWaitReference(const State & state, std::chrono::steady_clock::time_point now);
        /**
         * @brief A failure hasFailed found: true when the maneuver fails now
         * (the approach), false when the latch phase takes it up
         * (detail::RouteLandingFailure).
         */
        bool failOrRouteToLatchPhase(const std::string & code, const std::string & reason, bool recheck = true);
        Reference recheckOrFail(const State & state, std::chrono::steady_clock::time_point now,
            double from_acceleration, const std::string & reason, const std::string & code = std::string());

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
        /** code: the ManeuverReasonCode the landing then ends with (empty: MANEUVER_FAILED). */
        void failLatchPhase(const State & state, const std::string & reason, const std::string & code = std::string());
        /** The failed latch phase's reference: the push ramped down, then the position hold. */
        Reference failureReference(const State & state, std::chrono::steady_clock::time_point now);

        mutable std::mutex latch_phase_mutex_;
        LatchPhase latch_phase_ = LatchPhase::kApproach;
        std::optional<CablePushProfile> latch_push_;
        CablePushRiseGuard latch_push_rise_guard_;
        CableLatchPush latch_push_sequence_;
        CableHoldCheckReentries hold_check_reentries_;
        std::chrono::steady_clock::time_point latch_push_started_at_{};
        // Why the latch phase began (the contact cause), for the margin lines.
        std::string latch_push_cause_;
        // kRecheckWait: why the re-check runs, since when it waits, and the
        // push's ramp down to hover meanwhile.
        std::string recheck_wait_reason_;
        // The waiting re-check's failure code (a routed failure's own, else
        // MANEUVER_FAILED; a silent board without one: GRIPPER_NOT_READY).
        std::string recheck_wait_code_;
        std::chrono::steady_clock::time_point recheck_wait_since_{};
        CableHoldCheck::AccelerationRamp recheck_wait_ramp_;
        // A failure hasFailed routed to the latch phase, taken up by the
        // next reference (latchPhaseReference); guarded by latch_phase_mutex_.
        // recheck false: no CLOSED re-check (the gripper is no longer
        // commanded CLOSE: never back into the hold check), only the ramp-down.
        std::optional<std::string> routed_failure_;
        // Its ManeuverReasonCode: the landing ends with it if the re-check fails.
        std::string routed_failure_code_;
        bool routed_failure_recheck_ = true;
        // The code the failed latch phase ends the landing with (noteFailure).
        std::string latch_phase_failure_code_;
        std::chrono::steady_clock::time_point routed_failure_since_{};

        /**
         * @brief What the safety-margin failure lines report about the
         * conductor estimate and the reference (diagnosable from the flight
         * record alone, soak-4b S018): when the estimate was last updated,
         * how far each update moved it, when it froze, and the approach's
         * last reference velocity. Guarded by landing_diagnostics_mutex_.
         */
        mutable std::mutex landing_diagnostics_mutex_;
        std::optional<std::chrono::steady_clock::time_point> cable_estimate_updated_at_;
        std::optional<std::chrono::steady_clock::time_point> conductor_frozen_at_;
        double cable_estimate_last_jump_m_ = 0.0;
        double cable_estimate_largest_jump_m_ = 0.0;
        iii_drone::types::vector_t approach_reference_velocity_ = iii_drone::types::vector_t::Constant(
            std::numeric_limits<float>::quiet_NaN());
        /** Records a new conductor estimate (from perception) and how far it moved. */
        void noteCableEstimate(const iii_drone::types::pose_t & previous, bool had_previous,
            const iii_drone::types::pose_t & estimate);
        /** Records that the conductor estimate froze now. */
        void noteConductorFrozen();
        /** The landing's phase, conductor estimate and reference for a margin failure line. */
        std::string describeLandingContext() const;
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
         * vertical rise itself (detail::AboveTargetBoundViolated), and the
         * approach's motion margins (perpendicular velocity, yaw error, yaw
         * rate) no longer apply (detail::ApproachMotionMarginViolated); the V
         * gate still does.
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
