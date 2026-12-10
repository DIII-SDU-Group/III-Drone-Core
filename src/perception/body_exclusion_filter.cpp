/*****************************************************************************/
// Includes
/*****************************************************************************/

#include "iii_drone_core/perception/body_exclusion_filter.hpp"

#include <cmath>

#include <iii_drone_core/perception/single_line.hpp>

using namespace iii_drone::perception;
using iii_drone::types::point_t;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

bool ExclusionBox::Contains(const point_t & point) const {

    return point.x() >= min.x() && point.x() <= max.x()
        && point.y() >= min.y() && point.y() <= max.y()
        && point.z() >= min.z() && point.z() <= max.z();

}

std::optional<BodyExclusionFilter> BodyExclusionFilter::FromFlat(
    const std::vector<double> & flat,
    std::string & error
) {

    if (flat.size() % 6 != 0) {
        error = "body exclusion boxes need 6 values per box "
            "[min_x, min_y, min_z, max_x, max_y, max_z], got " + std::to_string(flat.size());
        return std::nullopt;
    }

    BodyExclusionFilter filter;

    for (std::size_t i = 0; i < flat.size(); i += 6) {

        for (std::size_t j = i; j < i + 6; ++j) {
            if (!std::isfinite(flat[j])) {
                error = "body exclusion box " + std::to_string(i / 6) + " has a non-finite value";
                return std::nullopt;
            }
        }

        ExclusionBox box{
            point_t(flat[i], flat[i + 1], flat[i + 2]),
            point_t(flat[i + 3], flat[i + 4], flat[i + 5])
        };

        if ((box.min.array() > box.max.array()).any()) {
            error = "body exclusion box " + std::to_string(i / 6) + " has a minimum above its maximum";
            return std::nullopt;
        }

        filter.boxes_.push_back(box);

    }

    return filter;

}

bool BodyExclusionFilter::Excludes(const point_t & point_in_drone) const {

    for (const ExclusionBox & box : boxes_) {
        if (box.Contains(point_in_drone)) {
            return true;
        }
    }

    return false;

}

RadarScanFilterResult iii_drone::perception::FilterRadarScan(
    const std::vector<point_t> & radar_points,
    const tf2::Transform & drone_from_mmwave,
    const RadarScanFilterParameters & parameters,
    const BodyExclusionFilter & body_filter
) {

    RadarScanFilterResult result;
    result.kept.reserve(radar_points.size());

    for (const point_t & point : radar_points) {

        if (!SingleLine::IsInFOV(
                point,
                parameters.min_point_dist,
                parameters.max_point_dist,
                parameters.view_cone_slope)) {
            result.out_of_fov++;
            continue;
        }

        const tf2::Vector3 in_drone = drone_from_mmwave * tf2::Vector3(point.x(), point.y(), point.z());
        const point_t drone_point(in_drone.x(), in_drone.y(), in_drone.z());

        if (body_filter.Excludes(drone_point)) {
            result.body++;
            continue;
        }

        result.kept.push_back(drone_point);

    }

    return result;

}
