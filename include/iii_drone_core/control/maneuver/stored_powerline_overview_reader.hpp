#pragma once

#include <chrono>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <iii_drone_core/adapters/powerline_adapter.hpp>
#include <iii_drone_interfaces/srv/get_powerline_overview.hpp>

namespace iii_drone::control::maneuver {

/**
 * Reads the stored powerline overview (the deploy workflow's conductors) from
 * the overview provider for a goal admission check. It never waits for the
 * service to appear: on a profile without the provider (or before it is up)
 * the read reports the service as unavailable at once.
 */
class StoredPowerlineOverviewReader {
public:
    struct Result {
        std::optional<iii_drone::adapters::PowerlineAdapter> powerline;
        /** Why there is no overview (empty when there is one). */
        std::string unavailable_reason;
    };

    explicit StoredPowerlineOverviewReader(rclcpp_lifecycle::LifecycleNode * node);

    Result Read(std::chrono::milliseconds timeout) const;

    /**
     * The straight-path conductor guard for one straight leg (see
     * straight_path_cable_guard.hpp). Returns the rejection sentence when the
     * leg crosses a stored conductor; nothing when it is clear, the guard is
     * disabled (guard_m <= 0) or there are no stored conductors, in which
     * case skipped_reason says why the leg was not checked.
     */
    std::optional<std::string> CheckStraightLeg(
        const iii_drone::types::point_t & start,
        const iii_drone::types::point_t & end,
        double guard_m,
        std::string & skipped_reason,
        std::chrono::milliseconds timeout = std::chrono::milliseconds(1000)) const;

private:
    rclcpp::CallbackGroup::SharedPtr callback_group_;
    rclcpp::Client<iii_drone_interfaces::srv::GetPowerlineOverview>::SharedPtr client_;
};

}  // namespace iii_drone::control::maneuver
