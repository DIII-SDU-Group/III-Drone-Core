#pragma once

#include <cmath>
#include <optional>

#include <iii_drone_interfaces/msg/powerline_overview_status.hpp>
#include <iii_drone_interfaces/msg/pylon_overview_status.hpp>

namespace iii_drone {
namespace perception {

/**
 * @brief The known corridor axis as a world-frame yaw (world: x north,
 * y west, z up), from the stored overviews.
 *
 * The pylon span is preferred when both pylons are stored and placeable (the
 * mission's waypoint provider prefers it too); otherwise the stored powerline
 * overview's projection-plane normal, which is the conductor direction. No
 * value when neither is valid in the current frame. A line has no direction:
 * the yaw is one of two equivalent values.
 */
inline std::optional<double> CorridorAxisWorldYaw(
    const iii_drone_interfaces::msg::PowerlineOverviewStatus * powerline_overview,
    const iii_drone_interfaces::msg::PylonOverviewStatus * pylon_overview,
    double minimum_pylon_span_m = 1.0
)
{
    if (pylon_overview && pylon_overview->valid && pylon_overview->overview_in_frame &&
        pylon_overview->overview.pylons.size() == 2)
    {
        const auto & a = pylon_overview->overview.pylons[0];
        const auto & b = pylon_overview->overview.pylons[1];
        const double dx = static_cast<double>(b.x) - static_cast<double>(a.x);
        const double dy = static_cast<double>(b.y) - static_cast<double>(a.y);
        if (std::isfinite(dx) && std::isfinite(dy) && std::hypot(dx, dy) >= minimum_pylon_span_m) {
            return std::atan2(dy, dx);
        }
    }

    if (powerline_overview && powerline_overview->valid && powerline_overview->overview_in_frame &&
        powerline_overview->line_count > 0)
    {
        const auto & normal = powerline_overview->overview.projection_plane.normal;
        if (std::isfinite(normal.x) && std::isfinite(normal.y) &&
            std::hypot(normal.x, normal.y) > 0.5)
        {
            return std::atan2(normal.y, normal.x);
        }
    }

    return std::nullopt;
}

}  // namespace perception
}  // namespace iii_drone
