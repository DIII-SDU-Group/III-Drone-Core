#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <atomic>
#include <future>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/trigger.hpp>

/*****************************************************************************/
// PX4:

#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/vehicle_angular_velocity.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/opti_track_pose_relay.hpp>
#include <iii_drone_core/utils/opti_track_body_alignment.hpp>
#include <iii_drone_core/utils/opti_track_calibration_file.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace utils {
namespace opti_track_pose_relay_node {

    /** Topic PX4's EKF2 takes external vision from. */
    constexpr const char * kVisualOdometryTopic = "/fmu/in/vehicle_visual_odometry";

    /** Relay health topic (diagnostic_msgs/DiagnosticStatus, always 2 Hz). */
    constexpr const char * kHealthTopic = "/opti_track/pose_relay/health";

    /** Readiness heartbeat (std_msgs/Header, 2 Hz only while fresh poses are forwarded). */
    constexpr const char * kFreshTopic = "/opti_track/pose_relay/fresh";

    /** DiagnosticStatus name of the relay, also the heartbeat's frame_id. */
    constexpr const char * kHealthName = "opti_track_pose_relay";
    /** Body-alignment calibration status (latched). */
    constexpr const char * kCalibrationStatusTopic = "/opti_track/pose_relay/calibration";
    constexpr const char * kCalibrationStatusName = "opti_track_body_alignment";
    /** Starts a body-alignment calibration session (std_srvs/Trigger). */
    constexpr const char * kCalibrationStartService = "/opti_track/pose_relay/calibration/start";
    /** Cancels the running session (std_srvs/Trigger). */
    constexpr const char * kCalibrationCancelService = "/opti_track/pose_relay/calibration/cancel";
    /**
     * Reads the calibration file again (std_srvs/Trigger): the Runtime API
     * calls it after it saved a calibration. Refused while armed.
     */
    constexpr const char * kCalibrationReloadService = "/opti_track/pose_relay/calibration/reload";
    /** The flight controller's body rates, used only while a session collects. */
    constexpr const char * kAngularVelocityTopic = "/fmu/out/vehicle_angular_velocity";

    /**
     * @brief What the relay forwards with: the loaded calibration, or why it
     * has none.
     */
    struct RelayCalibrationState {
        /** A valid calibration of the rigid body is loaded: poses are forwarded. */
        bool calibrated = false;
        /** Why it is not calibrated, or the warning of a calibration taken from the backup. */
        std::string reason;
        std::string file;
        opti_track_calibration_file::StoredCalibration calibration;
        bool from_backup = false;
    };

    /**
     * @brief Relays the OptiTrack pose of one rigid body from the SDU lab
     * gateway to PX4's EKF2 as external vision, and sets PX4's EKF global
     * origin while it has none.
     *
     * A boot-level entity of the runtime (opti_track profile): its settings
     * come from the environment (ReadPoseRelayConfiguration), never from III
     * managed parameters, and its body alignment from the calibration file.
     *
     * The lab side is a second rclcpp context in the lab's ROS domain
     * (lab_ros_domain_id) with its own node, executor and thread; it
     * subscribes /body_splitter/body_<rigid_body_id>/pose (best effort,
     * volatile, keep last 1). Every pose is converted to NED/FRD and, while a
     * valid calibration of the rigid body is loaded, aligned and forwarded on
     * arrival on /fmu/in/vehicle_visual_odometry, subject to the OutputGate.
     * Without a calibration nothing is forwarded, but the poses are still
     * received, so a calibration session can run. Everything else runs in the
     * process's own ROS domain: health on /opti_track/pose_relay/health
     * (always, 2 Hz), the readiness heartbeat on /opti_track/pose_relay/fresh
     * (2 Hz while a pose was forwarded within stale_timeout_s) and the origin
     * sender (VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN on /fmu/in/vehicle_command,
     * retried for as long as the relay runs, so PX4 may come up later).
     *
     * The calibration file is read at start and on
     * /opti_track/pose_relay/calibration/reload, never otherwise.
     *
     * With an unset rigid-body ID or any invalid setting the relay stays idle
     * instead of exiting (a supervised restart would only repeat the error):
     * it logs the error once and publishes only ERROR health naming it; it
     * has no lab side and publishes no odometry, heartbeat or origin.
     */
    class OptiTrackPoseRelayNode : public rclcpp::Node {
    public:
        /**
         * @brief Constructor. Takes the settings, then starts the lab side if
         * they are valid.
         *
         * @param configuration The settings and their errors (ReadPoseRelayConfiguration).
         * @param node_name The name of the node.
         * @param node_namespace The namespace of the node.
         * @param options The node options.
         */
        explicit OptiTrackPoseRelayNode(
            const opti_track_pose_relay::PoseRelayConfiguration & configuration,
            const std::string & node_name = "pose_relay",
            const std::string & node_namespace = "/opti_track",
            const rclcpp::NodeOptions & options = rclcpp::NodeOptions()
        );

        /**
         * @brief Destructor. Stops the lab side and shuts its context down.
         */
        ~OptiTrackPoseRelayNode() override;

        /**
         * @brief The settings.
         */
        const opti_track_pose_relay::PoseRelayParameters & parameters() const;

        /**
         * @brief Why the relay is idle: every invalid setting, empty when it relays.
         */
        const std::string & configuration_error() const;

        /**
         * @brief The calibration it forwards with, or why it has none.
         */
        RelayCalibrationState calibration_state();

        /**
         * @brief True once the lab side stopped on an error. The node's context
         * is then shut down, so the process ends and can be restarted.
         */
        bool lab_side_failed() const;

    private:
        std::vector<std::string> configuration_errors_;

        opti_track_pose_relay::PoseRelayParameters parameters_;

        std::string configuration_error_;

        std::string lab_topic_;

        /** Steady clock for throttled logs from either thread. */
        rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

        // Process ROS domain:
        rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr health_pub_;
        rclcpp::TimerBase::SharedPtr health_timer_;
        rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr visual_odometry_pub_;
        rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr fresh_pub_;
        rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub_;
        rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
        rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr vehicle_local_position_sub_;
        rclcpp::Subscription<px4_msgs::msg::EstimatorStatusFlags>::SharedPtr estimator_status_flags_sub_;

        // Lab ROS domain:
        rclcpp::Context::SharedPtr lab_context_;
        rclcpp::Node::SharedPtr lab_node_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr lab_pose_sub_;
        std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> lab_executor_;
        std::thread lab_thread_;
        std::atomic<bool> lab_side_failed_{false};

        // Set only when relaying.
        /** Guards gate_ and health_, shared by the lab thread and the health timer. */
        std::mutex relay_mutex_;
        std::optional<opti_track_pose_relay::OutputGate> gate_;
        std::optional<opti_track_pose_relay::RelayHealthMonitor> health_;
        std::atomic<bool> received_any_{false};

        // Only used from the process executor (subscriptions and the health timer).
        std::optional<opti_track_pose_relay::OriginSender> origin_sender_;
        uint8_t vehicle_system_id_ = 0;
        uint8_t vehicle_component_id_ = 0;
        uint64_t vehicle_timestamp_us_ = 0;
        bool reported_stale_ = true;
        int reports_without_pose_ = 0;

        /** Creates the publishers, subscriptions and lab side of a valid configuration. */
        void startRelaying();

        /** Converts and forwards one lab pose (lab thread). */
        void onLabPose(const geometry_msgs::msg::PoseStamped & message);

        /** Publishes health and the heartbeat, and sends the origin when due (process executor). */
        void onHealthTimer();

        void startLabSide();

        void stopLabSide();

        // Body-alignment calibration.
        /** The loaded calibration (guarded by relay_mutex_): nothing is forwarded without one. */
        RelayCalibrationState calibration_;
        /** Flight controller from rigid body, applied to every forwarded pose. */
        opti_track_body_alignment::Quaternion alignment_{1.0, 0.0, 0.0, 0.0};
        /** VehicleOdometry reset counter: bumped when the alignment changes, so EKF2 resets to it. */
        uint8_t reset_counter_ = 0;
        /** The alignment of the last pose forwarded to PX4 (guarded by relay_mutex_); none before the first. */
        std::optional<opti_track_body_alignment::BodyAlignment> forwarded_alignment_;
        opti_track_body_alignment::BodyAlignmentCalibrator calibrator_;
        opti_track_body_alignment::CalibrationSession session_;
        uint64_t sessions_started_ = 0;
        /**
         * The succeeded session whose result the relay has loaded from the
         * file: it is saved, so the Runtime API never saves it again (for
         * example from the latched status after its own restart).
         */
        std::string saved_session_id_;
        std::future<opti_track_body_alignment::CalibrationEstimate> fit_;
        int64_t last_pose_ns_ = 0;
        bool armed_ = false;
        /** Smallest arrival minus PX4 gyro sample time: maps PX4 times onto the steady clock. */
        std::optional<int64_t> gyro_clock_offset_ns_;
        rclcpp::Subscription<px4_msgs::msg::VehicleAngularVelocity>::SharedPtr angular_velocity_sub_;
        rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr calibration_pub_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibration_start_srv_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibration_cancel_srv_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibration_reload_srv_;
        rclcpp::TimerBase::SharedPtr calibration_timer_;

        /**
         * Reads the calibration file and forwards with it, or stops
         * forwarding when it is no valid calibration of the rigid body; the
         * odometry reset counter is bumped when the alignment changes.
         */
        RelayCalibrationState loadCalibration();
        void onCalibrationStart(std_srvs::srv::Trigger::Response & response);
        void onCalibrationCancel(std_srvs::srv::Trigger::Response & response);
        void onCalibrationReload(std_srvs::srv::Trigger::Response & response);
        void onCalibrationTimer();
        void endCollecting();
        void publishCalibrationStatus();

    };

    /**
     * @brief External vision sample for EKF2: NED pose, unknown velocity
     * frame with NaN velocity, angular velocity and velocity variance,
     * quality 0, reset counter 0.
     *
     * @param pose The pose in PX4's frames.
     * @param timestamp_us timestamp and timestamp_sample [us].
     * @param position_variance_m2 Variance of each position axis.
     * @param orientation_variance_rad2 Variance of each orientation axis.
     */
    px4_msgs::msg::VehicleOdometry MakeVisualOdometry(
        const opti_track_pose_relay::NedPose & pose,
        uint64_t timestamp_us,
        double position_variance_m2,
        double orientation_variance_rad2,
        uint8_t reset_counter = 0
    );

    /**
     * @brief VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN with param5 latitude, param6
     * longitude and param7 altitude, addressed like the other III vehicle
     * commands (source system and component 1, from external).
     */
    px4_msgs::msg::VehicleCommand MakeSetGpsGlobalOriginCommand(
        double latitude_deg,
        double longitude_deg,
        double altitude_m,
        uint64_t timestamp_us,
        uint8_t target_system,
        uint16_t target_component
    );

    /**
     * @brief The relay's DiagnosticStatus. Calibrated: level from the report,
     * message "forwarding: <report>" while it forwards, else the report's.
     * Not calibrated: ERROR, "not calibrated: <reason>; pose stream: <report>".
     * Values: input_rate_hz, output_rate_hz, last_input_age_ms,
     * max_input_gap_ms, lab_stamp_age_ms, stale, origin_sent, rigid_body_id,
     * rejected_samples ("nan" for an unknown number), forwarding (calibrated
     * and a pose forwarded within the stale timeout), calibrated,
     * calibration_message, calibration_file, calibrated_at,
     * calibration_source and the applied body_alignment_{roll,pitch,yaw}_deg
     * ("nan" when not calibrated).
     */
    diagnostic_msgs::msg::DiagnosticStatus MakeHealthStatus(
        const opti_track_pose_relay::HealthReport & report,
        bool origin_sent,
        int64_t rigid_body_id,
        const RelayCalibrationState & calibration
    );

    /**
     * @brief The calibration status: level OK when idle or succeeded, WARN
     * while collecting, ERROR when failed; values name the session, its
     * progress and quality, its result and whether it was saved (loaded
     * from the calibration file), the rigid body and calibration file,
     * whether a calibration is loaded and the applied alignment ("nan" when
     * none is).
     */
    diagnostic_msgs::msg::DiagnosticStatus MakeCalibrationStatus(
        const opti_track_body_alignment::CalibrationSession & session,
        int64_t now_ns,
        const RelayCalibrationState & calibration,
        int64_t rigid_body_id,
        bool result_saved = false
    );

} // namespace opti_track_pose_relay_node
} // namespace utils
} // namespace iii_drone
