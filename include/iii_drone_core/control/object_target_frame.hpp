#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <iii_drone_core/utils/types.hpp>

namespace iii_drone {
namespace control {

/**
 * @brief Object targets (fly-to-object, hover-by-object, cable landing) are
 * given in a frame fixed to the drone: the drone frame or a frame rigidly
 * attached to it (its TF parent chain reaches the drone frame, e.g. the cable
 * gripper). A Target's target_transform is the object's pose relative to that
 * frame at the target, so the drone's target pose is
 * w_T_c * ref_T_c^-1 * ref_T_drone, with ref_T_drone the frame's fixed body
 * offset. The mission trees use the drone frame.
 *
 * Any other frame is refused (user decision 2026-12-11). In the world frame
 * this composition took the drone's own moving pose as the offset, so the
 * target moved with the drone (SIM: a custom fly-to-object climbed in a spiral
 * to about 40 m).
 */

/**
 * @brief Why a target reference frame is refused, or no value when it is the
 * drone frame or fixed to it. parent_chain: the frame's TF ancestors, nearest
 * first.
 */
inline std::optional<std::string> ObjectTargetFrameRefusal(
    const std::string & reference_frame_id,
    const std::vector<std::string> & parent_chain,
    const std::string & drone_frame_id
) {
    if (reference_frame_id == drone_frame_id ||
        std::find(parent_chain.begin(), parent_chain.end(), drone_frame_id) != parent_chain.end())
    {
        return std::nullopt;
    }
    return "object target reference frame '" + reference_frame_id + "' is not fixed to the drone: "
        "fly-to-object and hover-by-object take only the drone frame '" + drone_frame_id +
        "' or a frame fixed to it (e.g. the cable gripper); a target in another frame could move with the drone";
}

/**
 * @brief The drone's target pose in the world (w_T_d) for an object at w_T_c,
 * the target transform ref_T_c in a drone-fixed frame and that frame's fixed
 * offset ref_T_drone (identity for the drone frame itself).
 */
inline iii_drone::types::transform_matrix_t ObjectTargetDroneTransform(
    const iii_drone::types::transform_matrix_t & w_T_c,
    const iii_drone::types::transform_matrix_t & ref_T_c,
    const iii_drone::types::transform_matrix_t & ref_T_drone
) {
    return w_T_c * ref_T_c.inverse() * ref_T_drone;
}

/**
 * @brief The stand-off of an object target: the length of its
 * target_transform translation (the object's offset from the target).
 */
inline double ObjectTargetStandoffM(const iii_drone::types::transform_matrix_t & ref_T_c) {
    return static_cast<double>(ref_T_c.block<3, 1>(0, 3).norm());
}

/**
 * @brief Why a fly-to-object or hover-by-object target is refused for its
 * stand-off, or no value. A target closer to the object than
 * /control/maneuver_controller/object_min_standoff_m (a zero transform: the
 * object itself) would put the aircraft on the object; the mission trees
 * stand off /behavior/target_cable_distance (1.5 m), which the schema keeps at
 * or above the minimum.
 */
inline std::optional<std::string> ObjectStandoffRefusal(
    const iii_drone::types::transform_matrix_t & ref_T_c,
    double min_standoff_m
) {
    const double standoff = ObjectTargetStandoffM(ref_T_c);
    if (std::isfinite(standoff) && standoff >= min_standoff_m) {
        return std::nullopt;
    }
    char reason[320];
    std::snprintf(reason, sizeof(reason),
        "the target is %.2f m from the object (target_transform translation): an object target needs a "
        "stand-off of at least %.2f m (/control/maneuver_controller/object_min_standoff_m); a zero offset "
        "puts the aircraft on the object",
        standoff, min_standoff_m);
    return std::string(reason);
}

}  // namespace control
}  // namespace iii_drone
