#pragma once

#include <chrono>
#include <cstdint>

#include <iii_drone_interfaces/msg/powerline.hpp>

namespace iii_drone {
namespace perception {

    enum class MapperState {
        idle,
        running,
        paused,
        frozen
    };

    /**
     * @brief The Powerline message's estimate for the lines the PL mapper
     * publishes in a state: measured only while Running and a radar scan was
     * fused within fresh_for (none fused since the reset: no lines yet, so
     * measured); Paused lines are predicted from the odometry; Frozen lines
     * are held relative to the drone; Idle publishes none.
     */
    inline uint8_t PowerlineEstimate(
        MapperState state,
        int64_t last_measurement_ns,
        int64_t now_ns,
        std::chrono::nanoseconds fresh_for
    ) {
        using Msg = iii_drone_interfaces::msg::Powerline;
        switch (state) {
            case MapperState::running:
                if (last_measurement_ns > 0 && now_ns - last_measurement_ns > fresh_for.count()) {
                    return Msg::ESTIMATE_PREDICTED;
                }
                return Msg::ESTIMATE_MEASURED;
            case MapperState::paused:
                return Msg::ESTIMATE_PREDICTED;
            case MapperState::frozen:
                return Msg::ESTIMATE_FROZEN;
            case MapperState::idle:
            default:
                return Msg::ESTIMATE_NONE;
        }
    }

    /**
     * @brief Whether a mapper command clears the lines. Asked for (reset), a
     * start from Idle, and a start from Frozen: frozen lines are held fixed
     * relative to the drone (right only on the cable) and, measured again,
     * would continue at wherever the aircraft has since carried them. On
     * 2026-12-08 the four overview lines frozen at 14:12 were still published
     * as in view at 14:35, 2.4-6 m off. A pause from Frozen keeps them: the
     * cable take-off holds them world-fixed from the cable on.
     */
    inline bool ResetOnCommand(bool reset_requested, MapperState previous, MapperState next) {
        if (reset_requested) return true;
        if (next != MapperState::running) return false;
        return previous == MapperState::idle || previous == MapperState::frozen;
    }

    /**
     * @brief Whether a published line may put the vehicle on the cable by its
     * distance from the gripper. Frozen lines are held fixed relative to the
     * drone, so they stay next to the gripper wherever the drone goes: alone
     * they are no evidence of a perch (2026-12-11, N65: a frozen mapper left
     * behind by a finished mission made Core report "on cable" on the ground
     * and refuse the takeoff). They count only with a confirmed gripper latch.
     * Measured, predicted (world-fixed by the odometry) and unspecified lines
     * count by distance as before.
     */
    inline bool LineDistanceCountsForOnCable(uint8_t estimate, bool gripper_latched) {
        using Msg = iii_drone_interfaces::msg::Powerline;
        if (estimate == Msg::ESTIMATE_FROZEN) {
            return gripper_latched;
        }
        return estimate != Msg::ESTIMATE_NONE;
    }

} // namespace perception
} // namespace iii_drone
