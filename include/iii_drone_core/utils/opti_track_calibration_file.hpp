#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <cstdint>
#include <optional>
#include <string>

#include <iii_drone_core/utils/opti_track_body_alignment.hpp>

/*****************************************************************************/
// Classes and functions
/*****************************************************************************/

/**
 * The OptiTrack pose relay's body-alignment calibration file (ROS-free).
 *
 * The calibration is host state, not a managed parameter: one small file on
 * the aircraft, by default $CONFIG_BASE_DIR/opti_track/calibration.yaml. The
 * Runtime API writes it (iii_drone_runtime.opti_track_calibration_file: a
 * temporary file, fsync, rename, the previous valid file kept as
 * <file>.bak) when a calibration succeeds or a legacy calibration is
 * imported; the relay only reads it, at start and on
 * /opti_track/pose_relay/calibration/reload. It is a flat YAML mapping of
 * scalars, one "key: value" per line:
 *
 *     schema: iii.opti-track-calibration/v1
 *     rigid_body_id: 10
 *     body_alignment_roll_deg: 1.1
 *     body_alignment_pitch_deg: -0.2
 *     body_alignment_yaw_deg: 88.47
 *     calibrated_at: "2026-12-07T10:11:12+00:00"
 *     source: "calibration"
 *     ... (metadata the relay does not need: residual, uncertainty, delay)
 *
 * The relay forwards nothing to PX4 without a valid calibration of its own
 * rigid body (LoadCalibration).
 */
namespace iii_drone {
namespace utils {
namespace opti_track_calibration_file {

    /** The schema line every calibration file carries. */
    constexpr const char * kCalibrationSchema = "iii.opti-track-calibration/v1";

    /** Largest calibration file read [bytes]. */
    constexpr std::size_t kMaxCalibrationFileBytes = 64 * 1024;

    /** The suffix of the previous valid calibration kept beside the file. */
    constexpr const char * kBackupSuffix = ".bak";

    /**
     * @brief A calibration as stored.
     */
    struct StoredCalibration {
        int64_t rigid_body_id = -1;
        opti_track_body_alignment::BodyAlignment alignment;
        /** When it was calibrated or imported (ISO 8601), informative. */
        std::string calibrated_at;
        /** calibration, legacy-import or rehearsal, informative. */
        std::string source;
        /** The relay's calibration session it came from, if any. */
        std::string session_id;
    };

    /**
     * @brief Parses a calibration file's text: the schema, a rigid-body ID
     * >= 0, and finite angles within roll [-180, 180], pitch [-90, 90] and
     * yaw [-180, 180] degrees are required; unknown keys are ignored.
     *
     * @param text The file's content.
     * @param error Set to why it is invalid.
     *
     * @return The calibration; empty when the text is invalid.
     */
    std::optional<StoredCalibration> ParseCalibration(const std::string & text, std::string & error);

    /**
     * @brief The outcome of loading the calibration for a rigid body.
     */
    struct CalibrationLoad {
        /** A valid calibration of the rigid body was found: the relay may forward. */
        bool calibrated = false;
        StoredCalibration calibration;
        /** Why it is not calibrated; when calibrated from the backup, why the file was not used. */
        std::string reason;
        /** The calibration came from <file>.bak because the file itself is unreadable or invalid. */
        bool from_backup = false;
    };

    /**
     * @brief Loads the calibration of a rigid body:
     * - no file: not calibrated (a removed file is never replaced by its backup);
     * - a valid file of another rigid body: not calibrated;
     * - a valid file of this rigid body: calibrated;
     * - an unreadable or invalid file: the backup <file>.bak when it is a
     *   valid calibration of this rigid body, else not calibrated.
     */
    CalibrationLoad LoadCalibration(const std::string & path, int64_t rigid_body_id);

} // namespace opti_track_calibration_file
} // namespace utils
} // namespace iii_drone
