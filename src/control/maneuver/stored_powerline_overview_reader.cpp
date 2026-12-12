#include <iii_drone_core/control/maneuver/stored_powerline_overview_reader.hpp>

#include <cstdio>
#include <future>

#include <iii_drone_core/control/straight_path_cable_guard.hpp>

namespace iii_drone::control::maneuver {

StoredPowerlineOverviewReader::StoredPowerlineOverviewReader(
    rclcpp_lifecycle::LifecycleNode * node
) {
    callback_group_ = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    client_ = node->create_client<iii_drone_interfaces::srv::GetPowerlineOverview>(
        "/mission/powerline_overview_provider/get_powerline_overview",
        rclcpp::ServicesQoS(),
        callback_group_);
}

StoredPowerlineOverviewReader::Result StoredPowerlineOverviewReader::Read(
    std::chrono::milliseconds timeout
) const {
    Result result;
    if (!client_ || !client_->service_is_ready()) {
        result.unavailable_reason = "the powerline overview provider is not available";
        return result;
    }
    auto request = std::make_shared<iii_drone_interfaces::srv::GetPowerlineOverview::Request>();
    auto future = client_->async_send_request(request);
    if (future.wait_for(timeout) != std::future_status::ready) {
        client_->remove_pending_request(future);
        result.unavailable_reason = "the powerline overview provider did not answer within " +
            std::to_string(timeout.count()) + " ms";
        return result;
    }
    const auto response = future.get();
    if (!response->success) {
        result.unavailable_reason = "no stored powerline overview";
        return result;
    }
    if (response->stored_powerline.lines.empty()) {
        result.unavailable_reason = "the stored powerline overview has no conductors";
        return result;
    }
    result.powerline = iii_drone::adapters::PowerlineAdapter(response->stored_powerline);
    return result;
}

std::optional<std::string> StoredPowerlineOverviewReader::CheckStraightLeg(
    const iii_drone::types::point_t & start,
    const iii_drone::types::point_t & end,
    double guard_m,
    std::string & skipped_reason,
    std::chrono::milliseconds timeout
) const {
    skipped_reason.clear();
    if (!(guard_m > 0.0)) {
        skipped_reason = "the straight-path conductor guard is disabled";
        return std::nullopt;
    }
    const auto overview = Read(timeout);
    if (!overview.powerline) {
        // Without stored conductors there is nothing to check the leg against
        // (a profile without the overview provider, or before the deploy
        // workflow stored one): the leg flies as it always has.
        skipped_reason = overview.unavailable_reason;
        return std::nullopt;
    }
    const auto violation = iii_drone::control::FindStraightPathCableViolation(
        start, end, iii_drone::control::ConductorLinesFromPowerline(*overview.powerline), guard_m);
    if (!violation) {
        return std::nullopt;
    }
    char where[160];
    std::snprintf(where, sizeof(where), "from [%.2f, %.2f, %.2f] to [%.2f, %.2f, %.2f] m: ",
        start.x(), start.y(), start.z(), end.x(), end.y(), end.z());
    return std::string(where) +
        iii_drone::control::DescribeStraightPathCableViolation(*violation, guard_m);
}

}  // namespace iii_drone::control::maneuver
