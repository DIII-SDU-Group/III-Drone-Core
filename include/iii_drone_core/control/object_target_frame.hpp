#pragma once

#include <algorithm>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <iii_drone_core/utils/types.hpp>

namespace iii_drone {
namespace control {

/**
 * @brief How the reference frame of an object target (fly-to-object,
 * hover-by-object, cable landing) relates the target transform to the drone.
 *
 * A Target's target_transform is the object's pose relative to the drone at
 * the target, expressed in the target's reference frame:
 * - DroneAttached (the drone frame, or a frame rigidly attached to it such as
 *   the cable gripper; the trees use this): the transform is in that body
 *   frame, and the body frame's fixed offset from the drone is applied.
 * - World (the world frame): the translation is the object's offset from the
 *   target position in world axes, the rotation the object's orientation
 *   relative to the drone's. The target is a fixed point relative to the
 *   object; it never depends on where the drone is.
 *
 * Until 2026-12-11 the body-frame composition was applied to every frame: a
 * "world" target took the drone's current world pose as the frame offset, so
 * the target moved with the drone (SIM: a custom fly-to-object climbed in a
 * spiral to about 40 m). Any other frame is refused.
 */
enum class ObjectTargetFrameKind {
    DroneAttached,
    World,
};

/**
 * @brief The kind of a target reference frame, from the frame's TF parent
 * chain (nearest parent first). No value: neither the world frame nor
 * attached to the drone (refused).
 */
inline std::optional<ObjectTargetFrameKind> ClassifyObjectTargetFrame(
    const std::string & reference_frame_id,
    const std::vector<std::string> & parent_chain,
    const std::string & drone_frame_id,
    const std::string & world_frame_id
) {
    if (reference_frame_id == drone_frame_id) {
        return ObjectTargetFrameKind::DroneAttached;
    }
    if (reference_frame_id == world_frame_id) {
        return ObjectTargetFrameKind::World;
    }
    if (std::find(parent_chain.begin(), parent_chain.end(), drone_frame_id) != parent_chain.end()) {
        return ObjectTargetFrameKind::DroneAttached;
    }
    return std::nullopt;
}

/**
 * @brief The drone's target pose in the world (w_T_d) for an object at w_T_c.
 *
 * @param w_T_c The object's pose in the world.
 * @param ref_T_c The target transform: the object relative to the drone at the
 * target, in the reference frame.
 * @param kind The reference frame's kind.
 * @param ref_T_drone DroneAttached only: the drone frame in the reference frame
 * (a fixed body offset; identity for the drone frame itself). Unused for World.
 */
inline iii_drone::types::transform_matrix_t ObjectTargetDroneTransform(
    const iii_drone::types::transform_matrix_t & w_T_c,
    const iii_drone::types::transform_matrix_t & ref_T_c,
    ObjectTargetFrameKind kind,
    const iii_drone::types::transform_matrix_t & ref_T_drone
) {
    if (kind == ObjectTargetFrameKind::DroneAttached) {
        return w_T_c * ref_T_c.inverse() * ref_T_drone;
    }

    // World: the object is at the target position plus the world-axes offset,
    // and turned by the relative rotation from the drone's orientation.
    iii_drone::types::transform_matrix_t w_T_d = iii_drone::types::transform_matrix_t::Identity();
    w_T_d.block<3, 3>(0, 0) = w_T_c.block<3, 3>(0, 0) * ref_T_c.block<3, 3>(0, 0).transpose();
    w_T_d.block<3, 1>(0, 3) = w_T_c.block<3, 1>(0, 3) - ref_T_c.block<3, 1>(0, 3);
    return w_T_d;
}

}  // namespace control
}  // namespace iii_drone
