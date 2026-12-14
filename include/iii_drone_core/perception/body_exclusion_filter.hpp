#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <tf2/LinearMath/Transform.h>

#include <iii_drone_core/utils/types.hpp>

/*****************************************************************************/
// Body exclusion filter
/*****************************************************************************/

namespace iii_drone {
namespace perception {

    /**
     * @brief An axis-aligned box in the drone frame (inclusive bounds).
     */
    struct ExclusionBox {
        iii_drone::types::point_t min;
        iii_drone::types::point_t max;

        bool Contains(const iii_drone::types::point_t & point) const;
    };

    /**
     * @brief Drops radar returns from the aircraft itself (gripper, GNSS
     * antennas, airframe): every point inside one of the boxes, given in the
     * drone frame, which the airframe does not move in. The radar sees these
     * parts in every scan at fixed positions, closer than any cable outside a
     * landing, and each would otherwise become a line next to the drone.
     */
    class BodyExclusionFilter {
    public:
        BodyExclusionFilter() = default;

        /**
         * @brief Boxes from the parameter's flat list: per box
         * [min_x, min_y, min_z, max_x, max_y, max_z] in metres, drone frame.
         * An empty list is no box. A length that is not a multiple of 6, a
         * non-finite value or a minimum above its maximum is refused with
         * the reason in error.
         */
        static std::optional<BodyExclusionFilter> FromFlat(
            const std::vector<double> & flat,
            std::string & error
        );

        bool Excludes(const iii_drone::types::point_t & point_in_drone) const;

        const std::vector<ExclusionBox> & boxes() const { return boxes_; }

    private:
        std::vector<ExclusionBox> boxes_;
    };

    struct RadarScanFilterParameters {
        float min_point_dist;
        float max_point_dist;
        float view_cone_slope;
    };

    struct RadarScanFilterResult {
        // Points that passed, in the drone frame.
        std::vector<iii_drone::types::point_t> kept;
        int out_of_fov{0};
        int body{0};
    };

    /**
     * @brief The PL mapper's input filter for a scan in the radar frame: the
     * field of view and range in the radar frame (SingleLine::IsInFOV), then
     * the static mount into the drone frame, then the body boxes.
     */
    RadarScanFilterResult FilterRadarScan(
        const std::vector<iii_drone::types::point_t> & radar_points,
        const tf2::Transform & drone_from_mmwave,
        const RadarScanFilterParameters & parameters,
        const BodyExclusionFilter & body_filter
    );

} // namespace perception
} // namespace iii_drone
