#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>

/*****************************************************************************/
// Classes and functions
/*****************************************************************************/

/**
 * ROS-free body-alignment calibration of the OptiTrack pose relay.
 *
 * A Motive rigid body takes the world axes at the moment it is created, so its
 * axes need not be the flight controller's: if the aircraft faced lab +y when
 * the body was created, PX4 takes a heading 90 degrees off and the position
 * controller pushes sideways. The rigid body and the flight controller are
 * bolted together, so the difference is one fixed rotation. It is measured
 * while the aircraft is moved by hand: over short windows, the rotation the
 * flight controller's gyro integrates (in its own axes) equals the rotation
 * OptiTrack measures (in the rigid body's axes) seen through that fixed
 * rotation. The fit uses neither PX4's attitude nor its heading, so a wrong
 * alignment cannot bias it.
 *
 * Frames: the rigid-body orientation is the relay's converted one (rigid body
 * forward-right-down to NED, see LabPoseToNed); the gyro is the flight
 * controller's forward-right-down body rate.
 */
namespace iii_drone {
namespace utils {
namespace opti_track_body_alignment {

    using Vector3 = std::array<double, 3>;
    /** w, x, y, z. */
    using Quaternion = std::array<double, 4>;

    /**
     * @brief The alignment as a rotation from the rigid body's axes to the
     * flight controller's: v_fc = R v_body, given as Z-Y-X Euler angles [deg].
     * Zero is identity.
     */
    struct BodyAlignment {
        double roll_deg = 0.0;
        double pitch_deg = 0.0;
        double yaw_deg = 0.0;
    };

    /** The rotation of an alignment as a unit quaternion (flight controller from rigid body). */
    Quaternion AlignmentQuaternion(const BodyAlignment & alignment);

    /** The alignment of a unit quaternion (flight controller from rigid body). */
    BodyAlignment AlignmentFromQuaternion(const Quaternion & fc_from_body);

    /**
     * @brief The flight controller's orientation from the rigid body's:
     * q_ned_from_fc = q_ned_from_body * conj(q_fc_from_body).
     */
    Quaternion ApplyAlignment(const Quaternion & ned_from_body, const Quaternion & fc_from_body);

    /**
     * @brief When a calibration is good enough, and how long it may take.
     */
    struct CalibrationCriteria {
        /** Length of the windows whose rotations are compared [s]. */
        double window_s = 0.25;
        /** A window counts when both rotations exceed this [deg]. */
        double min_window_rotation_deg = 4.0;
        /** Rotation the windows must add up to [deg]. */
        double required_rotation_deg = 720.0;
        /** Second over largest eigenvalue of the rotation axes' spread: rotation about at least two axes. */
        double min_axis_spread = 0.15;
        /** Largest weighted RMS angle between the fitted and measured window rotations [deg]. */
        double max_residual_deg = 6.0;
        /** Largest uncertainty of the fitted rotation [deg]. */
        double max_uncertainty_deg = 0.5;
        /** Largest OptiTrack-after-gyro delay searched [s]. */
        double max_lag_s = 0.3;
        /** Smallest correlation of the rotation rates at the chosen delay. */
        double min_lag_correlation = 0.7;
        /** Samples older than this are dropped [s]. */
        double max_history_s = 240.0;
    };

    /**
     * @brief The fit of the samples collected so far.
     */
    struct CalibrationEstimate {
        /** A rotation could be fitted at all. */
        bool valid = false;
        /** Every criterion holds: the calibration can be ended and used. */
        bool converged = false;
        /** Flight controller from rigid body. */
        Quaternion fc_from_body{1.0, 0.0, 0.0, 0.0};
        BodyAlignment alignment;
        /** Windows used. */
        std::size_t windows = 0;
        /** Rotation the used windows add up to [deg]. */
        double rotation_deg = 0.0;
        /** Second over largest eigenvalue of the rotation axes' spread. */
        double axis_spread = 0.0;
        /** Weighted RMS angle between fitted and measured window rotations [deg]. */
        double residual_deg = 0.0;
        /** Uncertainty of the fitted rotation [deg]. */
        double uncertainty_deg = 0.0;
        /** OptiTrack delay after the gyro at the best rate correlation [s]. */
        double lag_s = 0.0;
        /** Correlation of the rotation rates at that delay. */
        double lag_correlation = 0.0;
        /** 0 to 1: how far along the slowest criterion is. */
        double progress = 0.0;
        /** What the operator should do next. */
        std::string hint;
    };

    /**
     * @brief Collects rigid-body orientations and gyro rates and fits the
     * alignment. Times are nanoseconds on one clock. Not thread-safe.
     */
    class BodyAlignmentCalibrator {
    public:
        explicit BodyAlignmentCalibrator(const CalibrationCriteria & criteria = CalibrationCriteria());

        /** A rigid-body orientation (NED from body, see LabPoseToNed). */
        void AddBodyOrientation(int64_t time_ns, const Quaternion & ned_from_body);

        /** A flight-controller body rate [rad/s], forward-right-down. */
        void AddGyro(int64_t time_ns, const Vector3 & rate_rad_s);

        /** Fits the samples collected so far. */
        CalibrationEstimate Fit() const;

        /** Drops every sample. */
        void Reset();

        std::size_t body_samples() const;
        std::size_t gyro_samples() const;

        const CalibrationCriteria & criteria() const;

    private:
        struct BodySample {
            int64_t time_ns;
            Quaternion orientation;
        };
        struct GyroSample {
            int64_t time_ns;
            Vector3 rate;
            /** Integrated orientation at time_ns, from the first gyro sample. */
            Quaternion integrated;
        };

        void prune(int64_t newest_ns);

        CalibrationCriteria criteria_;
        std::deque<BodySample> body_;
        std::deque<GyroSample> gyro_;
    };

    /**
     * @brief State of a calibration session.
     */
    enum class SessionState {
        IDLE,
        COLLECTING,
        SUCCEEDED,
        FAILED,
        CANCELLED
    };

    /** idle, collecting, succeeded, failed, cancelled. */
    const char * SessionStateName(SessionState state);

    /**
     * @brief A calibration session: started by the operator, fed while the
     * aircraft is moved by hand, ended by the fit converging (succeeded), the
     * timeout or an abort (failed), or the operator (cancelled). Times are
     * nanoseconds on one clock. Not thread-safe.
     */
    class CalibrationSession {
    public:
        explicit CalibrationSession(double timeout_s = 180.0);

        /** Starts a session; false (and why) when one is already collecting. */
        bool Start(int64_t now_ns, const std::string & session_id, std::string & reason);

        /** Ends a collecting session as cancelled; false when none is collecting. */
        bool Cancel(int64_t now_ns, const std::string & reason);

        /** Ends a collecting session as failed. */
        void Abort(int64_t now_ns, const std::string & reason);

        /** Takes the latest fit; ends the session when it converged or timed out. */
        void Update(int64_t now_ns, const CalibrationEstimate & estimate);

        bool collecting() const;
        SessionState state() const;
        const std::string & session_id() const;
        const std::string & message() const;
        /** Since start, or the session's length once it ended [s]. */
        double elapsed_s(int64_t now_ns) const;
        double timeout_s() const;
        const CalibrationEstimate & estimate() const;
        /** The converged alignment of a succeeded session. */
        const BodyAlignment & result() const;

    private:
        double timeout_s_;
        SessionState state_ = SessionState::IDLE;
        std::string session_id_;
        std::string message_ = "no calibration has run";
        int64_t start_ns_ = 0;
        int64_t end_ns_ = 0;
        CalibrationEstimate estimate_;
        BodyAlignment result_;
    };

} // namespace opti_track_body_alignment
} // namespace utils
} // namespace iii_drone
