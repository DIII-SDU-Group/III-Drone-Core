#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/msg/powerline.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/math.hpp>
#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/timestamp.hpp>
#include <iii_drone_core/utils/history.hpp>

#include <iii_drone_core/adapters/powerline_adapter.hpp>

/*****************************************************************************/
// Std:

#include <vector>
#include <mutex>
#include <shared_mutex>
#include <memory>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace perception {

    /**
     * @brief Class for computing the powerline direction and converting to ROS2 message, as well as Kalman Filtering.
     */
    class PowerlineDirection {
    public:
        /**
         * @brief Default constructor.
         * 
         * @param parameters The powerline direction parameters.
         */
        PowerlineDirection(iii_drone::configuration::Configuration::SharedPtr parameters);

        /**
         * @brief Destructor.
         */
        ~PowerlineDirection();

        /**
         * @brief Converts to pose stamped message.
         * 
         * @param drone_frame_id The drone frame id.
         * 
         * @return geometry_msgs::msg::PoseStamped The pose stamped message.
         */
        const geometry_msgs::msg::PoseStamped ToPoseStampedMsg(const std::string & drone_frame_id) const;

        /**
         * @brief Converts to quaternion stamped message.
         * 
         * @param drone_frame_id The drone frame id.
         * 
         * @return geometry_msgs::msg::QuaternionStamped The quaternion stamped message.
         */
        const geometry_msgs::msg::QuaternionStamped ToQuaternionStampedMsg(const std::string & drone_frame_id) const;

        /**
         * @brief What Update() did with one camera measurement.
         */
        enum class UpdateResult {
            /** The measurement initialized the estimate. */
            initialized,
            /** The measurement updated the estimate. */
            accepted,
            /** No drone attitude yet, or no cable in view: not used. */
            skipped,
            /** The measurement or the drone attitude is not finite. */
            rejected_non_finite,
        };

        /**
         * @brief Runs the Kalman Filter update step from an observed yaw angle.
         *
         * Every finite camera measurement is fused: the direction is not
         * compared with a stored overview (user decision 2026-12-11).
         * 
         * @param pl_yaw The observed powerline yaw.
         *
         * @return What was done with the measurement.
         */
        UpdateResult Update(float pl_yaw);

        /**
         * @brief Whether the fused estimate is finite. Without an estimate:
         * true.
         */
        bool FusedDirectionFinite() const;

        /**
         * @brief Runs the Kalman Filter predict step from a drone quaternion.
         * 
         * @param drone_quat The drone quaternion.
         */
        void Predict(const iii_drone::types::quaternion_t & drone_quat);

        /**
         * @brief Clears retained direction and Kalman-filter state.
         */
        void Reset();

        /**
         * @brief Whether at least one camera observation has initialized the
         * powerline direction estimate.
         *
         * An identity quaternion is a valid direction, so callers must not use
         * its numeric value as an initialization sentinel.
         */
        bool HasEstimate() const;

        /**
         * @brief Updates the PowerlineAdapter object.
         * 
         * @param msg The powerline ROS2 message.
         */
        void UpdatePowerlineAdapter(const iii_drone_interfaces::msg::Powerline::SharedPtr msg);

        /**
         * @brief Powerline quaternion getter.
         */
        const iii_drone::types::quaternion_t quaternion() const;

        /**
         * @brief Stamp getter.
         */
        const rclcpp::Time stamp() const;

        /**
         * @brief Shared pointer type.
         */
        typedef std::shared_ptr<PowerlineDirection> SharedPtr;

    private:
        /**
         * @brief Time stamp for latest change.
        */
        iii_drone::utils::Timestamp stamp_;

        /**
         * @brief The powerline direction parameters.
        */
        iii_drone::configuration::Configuration::SharedPtr configuration_;

        /**
         * @brief Checks if any cable is in the field of view
         * 
         * @return bool True if any cable is in the field of view
         */
        bool anyCableInFOV() const;

        /**
         * @brief Computes the powerline euler angles from observed powerline yaw.
         * 
         * @param pl_yaw The observed powerline yaw.
         * @param drone_quat The drone quaternion.
         * 
         * @return iii_drone::types::euler_angles_t The powerline euler angles.
        */
        const iii_drone::types::euler_angles_t computePowerlineEulerAngles(
            const float & pl_yaw,
            const iii_drone::types::quaternion_t & drone_quat
        );

        /**
         * @brief Maps the angle into continuous range based on current angle
         * 
         * @param curr_angle Current angle
         * @param new_angle New angle
         * 
         * @return float Mapped angle
         */
        float mapAngle(
            float curr_angle, 
            float new_angle
        ) const;

        /**
         * @brief Maps the angle into continuous range based on current angle
         * 
         * @param curr_angle Current angle
         * @param new_angle New angle
         * 
         * @return float Mapped angle
         */
        float mapAngle2(
            float curr_angle, 
            float new_angle
        ) const;

        /**
         * @brief Maps the angle back into the correct range after having performed the Kalman filter
         * 
         * @param angle Angle to map
         * 
         * @return float Back mapped angle
         */
        float backmapAngle( float angle) const;

        /**
         * @brief Struct for holding Kalman filtering data
         */
        typedef struct {

            float state_est;
            float var_est;

        } kf_est_t;

        /**
         * @brief Kalman filter estimates
        */
        kf_est_t pl_angle_est_[3];

        /**
         * @brief The world yaw of the previous accepted measurement, which
         * keeps the line direction continuous between measurements (was a
         * function-static shared by every instance and never reset).
        */
        float world_pl_yaw_ = 0.0F;

        /**
         * @brief Resets the Kalman filter estimates
         */
        void resetKalmanFilter();

        /**
         * @brief The drone quaternions
        */
        iii_drone::utils::History<iii_drone::types::quaternion_t> drone_quat_history_;

        /**
         * @brief The powerline quaternion
        */
        iii_drone::utils::History<iii_drone::types::quaternion_t> pl_quat_history_;

        /**
         * @brief The Powerline object
        */
        iii_drone::adapters::PowerlineAdapter pl_;

        /**
         * @brief Mutex for powerline access.
        */
        mutable std::shared_mutex pl_mutex_;

    };


} // namespace perception
} // namespace iii_drone
