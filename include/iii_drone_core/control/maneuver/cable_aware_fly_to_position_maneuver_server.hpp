#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <chrono>
#include <optional>
#include <mutex>

#include <iii_drone_configuration/configuration.hpp>

#include <iii_drone_core/adapters/powerline_adapter.hpp>
#include <iii_drone_core/adapters/reference_trajectory_adapter.hpp>
#include <iii_drone_core/adapters/state_adapter.hpp>
#include <iii_drone_core/control/combined_drone_awareness_handler.hpp>
#include <iii_drone_core/control/maneuver/hover_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/maneuver.hpp>
#include <iii_drone_core/control/maneuver/maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/maneuver_types.hpp>
#include <iii_drone_core/control/trajectory_generator_client.hpp>
#include <iii_drone_core/utils/atomic.hpp>
#include <iii_drone_core/utils/math.hpp>
#include <iii_drone_core/utils/types.hpp>

#include <iii_drone_interfaces/action/cable_aware_fly_to_position.hpp>
#include <iii_drone_interfaces/srv/get_powerline_overview.hpp>

namespace iii_drone {
namespace control {
namespace maneuver {

    class CableAwareFlyToPositionManeuverServer : public ManeuverServer {
        using CableAwareFlyToPosition = iii_drone_interfaces::action::CableAwareFlyToPosition;
        using GoalHandleCableAwareFlyToPosition = rclcpp_action::ServerGoalHandle<CableAwareFlyToPosition>;

    public:
        CableAwareFlyToPositionManeuverServer(
            rclcpp_lifecycle::LifecycleNode * node,
            CombinedDroneAwarenessHandler::SharedPtr combined_drone_awareness_handler,
            const std::string & action_name,
            unsigned int wait_for_execute_poll_ms,
            unsigned int evaluate_done_poll_ms,
            iii_drone::configuration::Configuration::SharedPtr parameters,
            iii_drone::control::TrajectoryGeneratorClient::SharedPtr trajectory_generator_client
        );

        bool CanExecuteManeuver(
            const Maneuver & maneuver,
            const iii_drone::adapters::CombinedDroneAwarenessAdapter & drone_awareness
        ) const override;

        iii_drone::adapters::CombinedDroneAwarenessAdapter ExpectedAwarenessAfterExecution(const Maneuver & maneuver) override;

    private:
        maneuver_type_t maneuver_type() const override;
        void startExecution(Maneuver & maneuver) override;
        bool canCancel() override;
        std::optional<ControlledCancellationConfig> controlledCancellationConfig() const override;
        bool rebaseExecution(const State & stopped_state, std::string & reason) override;
        iii_drone::control::Reference computeReference(const iii_drone::control::State & state) override;
        std::optional<TransitFollowingErrorPhase> transitFollowingErrorPhase() const override;
        bool hasSucceeded(Maneuver & maneuver) override;
        bool hasFailed(Maneuver & maneuver) override;
        std::shared_ptr<void> getFeedback(Maneuver & maneuver) override;
        void publishResultAndFinalize(Maneuver & maneuver, maneuver_result_type_t maneuver_result_type) override;
        void registerReferenceCallbackOnSuccess(const Maneuver & maneuver) override;
        bool validateManeuverParameters(const fly_to_position_maneuver_params_t & maneuver_params) const;
        bool hasStoredPowerlineOverview() const;
        std::optional<iii_drone::adapters::PowerlineAdapter> storedPowerlineOverview() const;
        bool targetSatisfiesCableClearance(
            const fly_to_position_maneuver_params_t & maneuver_params,
            const iii_drone::adapters::PowerlineAdapter & powerline
        ) const;
        double distanceToCable(
            const iii_drone::types::point_t & point,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            const iii_drone::adapters::SingleLineAdapter & line
        ) const;
        Eigen::Vector3d cableDirection(
            const iii_drone::adapters::PowerlineAdapter & powerline,
            const iii_drone::adapters::SingleLineAdapter & line
        ) const;

        iii_drone::configuration::Configuration::SharedPtr configuration_;
        iii_drone::control::TrajectoryGeneratorClient::SharedPtr trajectory_generator_client_;
        iii_drone::utils::Atomic<iii_drone::control::Reference> target_reference_;
        // The fixed point the vehicle holds while the initial plan is
        // computed, and where the plan starts: the predecessor's terminal
        // rest command if this maneuver continues from one, else the
        // measured position (and yaw) when planning began, at rest. The plan
        // starts exactly there, so the planned stream continues the hold
        // however long the plan took.
        iii_drone::control::Reference planningAnchor(const State & state) const;
        iii_drone::control::Reference planningHoldReference() const;
        // The plan's start state at the anchor.
        iii_drone::control::State planningStartState(
            const iii_drone::control::Reference & anchor, const State & state) const;
        // The lowest altitude the plan may reach: the ground estimate plus
        // the minimum target altitude.
        std::optional<double> planningAltitudeFloor() const;
        // The planning time limit (read at use) and how long the initial plan
        // has taken so far.
        double planningTimeLimit() const;
        double planningElapsed() const;

        iii_drone::utils::Atomic<bool> first_iteration_ = true;
        iii_drone::utils::Atomic<bool> waiting_for_initial_plan_ = false;
        mutable std::mutex planning_mutex_;
        std::optional<iii_drone::control::Reference> planning_anchor_;
        std::chrono::steady_clock::time_point planning_started_{};
        // Initial plans requested for this goal (a rebase plans again).
        int plans_requested_ = 0;
        // The predecessor's terminal-hold rest command when this maneuver
        // continues from it; held while the initial plan is computed so the
        // command stays continuous with what the vehicle was holding.
        mutable std::mutex terminal_seed_mutex_;
        std::optional<iii_drone::control::Reference> terminal_seed_;
        iii_drone::utils::Atomic<bool> has_failed_ = false;
        mutable std::mutex terminal_hold_mutex_;
        std::shared_ptr<TerminalTrackingHold> terminal_hold_;
        std::optional<iii_drone::adapters::PowerlineAdapter> execution_powerline_;
        rclcpp::CallbackGroup::SharedPtr powerline_overview_client_cb_group_;
        rclcpp::Client<iii_drone_interfaces::srv::GetPowerlineOverview>::SharedPtr get_powerline_overview_client_;
    };

} // namespace maneuver
} // namespace control
} // namespace iii_drone
