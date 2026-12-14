/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_core/control/combined_drone_awareness_handler.hpp>
#include <iii_drone_core/control/object_target_frame.hpp>
#include <iii_drone_core/perception/powerline_estimate.hpp>
#include <iii_drone_core/utils/vehicle_clock.hpp>

#include <cstdio>
#include <algorithm>
#include <cmath>
#include <utility>

namespace {
int64_t steadyNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

template<class Function> class ScopeExit {
public:
    explicit ScopeExit(Function function) : function_(std::move(function)) {}
    ~ScopeExit() { function_(); }
    ScopeExit(const ScopeExit &) = delete;
    ScopeExit & operator=(const ScopeExit &) = delete;
private:
    Function function_;
};

template<class Function> ScopeExit<Function> onScopeExit(Function function) {
    return ScopeExit<Function>(std::move(function));
}
}  // namespace

using namespace iii_drone::control;
using namespace iii_drone::utils;
using namespace iii_drone::types;
using namespace iii_drone::math;
using namespace iii_drone::adapters;

using VehicleStatusAdapterHistory = iii_drone::utils::History<iii_drone::adapters::px4::VehicleStatusAdapter>;
using VehicleOdometryAdapterHistory = iii_drone::utils::History<iii_drone::adapters::px4::VehicleOdometryAdapter>;
using PowerlineAdapterHistory = iii_drone::utils::History<iii_drone::adapters::PowerlineAdapter>;
using GripperStatusAdapterHistory = iii_drone::utils::History<iii_drone::adapters::GripperStatusAdapter>;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

CombinedDroneAwarenessHandler::CombinedDroneAwarenessHandler(
    iii_drone::configuration::Configuration::SharedPtr params,
    tf2_ros::Buffer::SharedPtr tf_buffer,
    rclcpp_lifecycle::LifecycleNode * node,
    bool debug
) : configuration_(params),
    tf_buffer_(tf_buffer),
    node_(node) {

    debug_ = debug;

    // PX4 external modes are setpoint-driven modes just like the standard
    // OFFBOARD state.  Keep them offboard-equivalent from startup so maneuvers
    // can execute immediately after an external mode is selected.  The
    // registration service remains available for additional application modes.
    offboard_nav_state_ids_.Store({
        px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD,
        px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL1,
        px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL2,
        px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL3,
        px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL4,
        px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL5,
        px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL6,
        px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL7,
        px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL8
    });

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::CombinedDroneAwarenessHandler(): Creating publishers");

    combined_drone_awareness_pub_ = node_->create_publisher<iii_drone_interfaces::msg::CombinedDroneAwareness>(
        "combined_drone_awareness",
        10
    );

	rclcpp::QoS px4_sub_qos(rclcpp::KeepLast(1));
	px4_sub_qos.transient_local();
	px4_sub_qos.best_effort();

    target_pub_ = node_->create_publisher<iii_drone_interfaces::msg::Target>(
        "target",
        10
    );

    target_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
        "target_pose",
        10
    );

    target_drone_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
        "target_drone_pose",
        10
    );


}

CombinedDroneAwarenessHandler::~CombinedDroneAwarenessHandler() {

    stopOdometryIngress();
    callback_lifetime_.Close();

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::~CombinedDroneAwarenessHandler(): Destroying CombinedDroneAwarenessHandler");

    if (is_started_) {
        Stop();
    }

}

void CombinedDroneAwarenessHandler::Start() {

    if (is_started_) {

        RCLCPP_ERROR(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): CombinedDroneAwarenessHandler is already started");

        return;

    }

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): Starting CombinedDroneAwarenessHandler");

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): Creating tf_broadcaster_");

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node_);

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): Creating history and atomic member objects");
    vehicle_status_adapter_history_ = std::make_shared<VehicleStatusAdapterHistory>(1);
    vehicle_odometry_adapter_history_ = std::make_shared<VehicleOdometryAdapterHistory>(2);
    measured_odometry_.Store(std::nullopt);
    powerline_adapter_history_ = std::make_shared<PowerlineAdapterHistory>(1);
    gripper_status_adapter_history_ = std::make_shared<GripperStatusAdapterHistory>(1);
    last_gripper_open_.reset();
    {
        // What counts as a latch (runtime-editable): read whenever a CLOSED
        // run begins, as Mission's GripperBoardHistory does.
        std::lock_guard<std::mutex> lock(gripper_evidence_mutex_);
        gripper_evidence_ = GripperEvidence();
        gripper_evidence_.SetLatchCriteriaSource(
            [configuration = configuration_]() { return LatchCriteriaFrom(*configuration); });
    }
    ground_tf_published_altitude_ = std::numeric_limits<double>::quiet_NaN();
    local_reference_altitude_amsl_.store(std::numeric_limits<double>::quiet_NaN());
    {
        std::lock_guard<std::mutex> lock(odometry_ingest_mutex_);
        latest_local_reset_.reset();
        verified_local_reset_.reset();
        pending_odometry_.reset();
        local_provenance_invalid_ = false;
        ++odometry_source_epoch_;
        position_epoch_ = 0;
        odometry_ingress_next_ = 0;
        odometry_ingress_count_ = 0;
        odometry_ingress_total_callbacks_ = 0;
        accepted_odometry_samples_ = 0;
        latest_accepted_odometry_available_ = false;
    }
    ground_altitude_estimate_ = std::make_shared<iii_drone::utils::Atomic<double>>(0.0);
    ground_altitude_estimate_amsl_ = std::make_shared<iii_drone::utils::Atomic<double>>(0.0);
    target_adapter_ = std::make_shared<iii_drone::utils::Atomic<TargetAdapter>>();
    
    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): Creating Register Offboard Mode service");

    register_offboard_mode_srv_ = node_->create_service<iii_drone_interfaces::srv::RegisterOffboardMode>(
        "register_offboard_mode",
        [this](
            const std::shared_ptr<iii_drone_interfaces::srv::RegisterOffboardMode::Request> request, 
            std::shared_ptr<iii_drone_interfaces::srv::RegisterOffboardMode::Response>
        ) {
            if (request->deregister) {
                deregisterOffboardMode(request->mode_id);
            } else {
                registerOffboardMode(request->mode_id);
            }
        }
    );

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): Creating ground altitude estimate");
    {
        std::lock_guard<std::mutex> lock(ground_estimator_mutex_);
        ground_estimator_ = GroundAltitudeEstimator();
    }

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): Creating combined_drone_awareness_");
    combined_drone_awareness_adapter_ = std::make_shared<Atomic<CombinedDroneAwarenessAdapter>>();

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): Updating combined drone awareness");
    updateCombinedDroneAwareness();

    if (debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): Creating combined drone awareness publish timer");
    combined_drone_awareness_pub_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(configuration_->GetParameter("/control/maneuver_controller/combined_drone_awareness_pub_period_ms").as_int()),
        [this]() {
            if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::combined_drone_awareness_pub_timer_: Publishing combined drone awareness");

            // CombinedDroneAwarenessAdapter adapter = combined_drone_awareness();
            
            // iii_drone_interfaces::msg::CombinedDroneAwareness msg;

            // msg.state = StateAdapter(cda.state).ToMsg();
            // msg.armed = cda.armed;
            // msg.offboard = cda.offboard;
            // msg.has_target = cda.has_target();
            // msg.target = cda.target_adapter.ToMsg();
            // msg.target_position_known = cda.target_position_known;
            // msg.drone_location = (uint8_t)cda.drone_location;
            // msg.on_cable_id = cda.on_cable_id;
            // msg.ground_altitude_estimate = cda.ground_altitude_estimate;
            // msg.ground_altitude_estimate_amsl = cda.ground_altitude_estimate_amsl;
            // msg.gripper_open = cda.gripper_open;

            // A gripper status frame goes stale without a new message: the
            // board is silent. Recompute the location when latched changes.
            const auto now = vehicle_now();
            if ((*combined_drone_awareness_adapter_)->gripper_latched() != gripper_latched(now)) {
                updateCombinedDroneAwarenessFromGripperStatus();
            }

            CombinedDroneAwarenessAdapter published = *combined_drone_awareness_adapter_;
            {
                std::lock_guard<std::mutex> lock(gripper_evidence_mutex_);
                published.gripper_status_age_s() = static_cast<float>(gripper_evidence_.StatusAgeS(now));
            }
            const auto hover_thrust = measured_hover_thrust();
            published.measured_hover_thrust() = hover_thrust
                ? static_cast<float>(hover_thrust->hover_thrust)
                : std::numeric_limits<float>::quiet_NaN();

            if (combined_drone_awareness_pub_->is_activated()) combined_drone_awareness_pub_->publish(published.ToMsg());

        }
    );

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): Creating subscribers");
	rclcpp::QoS px4_sub_qos(rclcpp::KeepLast(1));
	px4_sub_qos.transient_local();
	px4_sub_qos.best_effort();

    vehicle_status_sub_ = node_->create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status_v1",
        px4_sub_qos,
        [this](const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
            if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::vehicle_status_sub_: Vehicle status received");
            const auto external_modes = offboard_nav_state_ids_.Load();
            const bool external_mode = std::find(
                external_modes.begin(), external_modes.end(), msg->nav_state) !=
                external_modes.end();
            vehicle_navigation_evidence_.Store(AdvanceVehicleNavigation(
                vehicle_navigation_evidence_.Load(), *msg,
                vehicle_now(), external_mode));
            iii_drone::adapters::px4::VehicleStatusAdapter adapter(*msg);
            vehicle_status_adapter_history_->Store(adapter);
            updateCombinedDroneAwarenessFromVehicleStatus();
        }
    );

    vehicle_land_detected_sub_ = node_->create_subscription<px4_msgs::msg::VehicleLandDetected>(
        "/fmu/out/vehicle_land_detected",
        px4_sub_qos,
        [this, lifetime = callback_lifetime_.token()](const px4_msgs::msg::VehicleLandDetected::SharedPtr msg) {
            const auto alive = lifetime.Enter();
            if (!alive.owns_lock()) return;
            px4_land_state_.Store(Px4LandState{
                msg->landed, msg->maybe_landed, msg->ground_contact,
                vehicle_now()});
        }
    );

    vehicle_local_position_setpoint_sub_ = node_->create_subscription<px4_msgs::msg::VehicleLocalPositionSetpoint>(
        "/fmu/out/vehicle_local_position_setpoint",
        px4_sub_qos,
        [this, lifetime = callback_lifetime_.token()](const px4_msgs::msg::VehicleLocalPositionSetpoint::SharedPtr msg) {
            const auto alive = lifetime.Enter();
            if (!alive.owns_lock()) return;
            const auto now = vehicle_now();
            const double thrust_up = -static_cast<double>(msg->thrust[2]);
            px4_thrust_setpoint_.Store(Px4ThrustSetpoint{
                thrust_up, -static_cast<double>(msg->acceleration[2]), now});
            // Free flight only: on the cable the vehicle is held and the
            // thrust says nothing about its weight.
            double speed = NAN;
            double vertical_speed = NAN;
            if (state_available()) {
                const auto velocity = GetState().velocity();
                speed = velocity.norm();
                vertical_speed = velocity(2);
            }
            // Pressed against the conductor (the board reports CLOSED, or the
            // cable landing pushes) the commanded thrust is not the hover
            // thrust: never measured there.
            const bool free_flight = px4_airborne(now) && !on_cable() &&
                !gripper_evidence().ClosedFrameFresh(now) && !cable_contact_.load();
            HoverThrustMeter::Limits limits;
            limits.max_speed = configuration_->GetParameter("/control/maneuver_controller/hover_thrust_meter_max_speed").as_double();
            limits.max_vertical_speed = configuration_->GetParameter("/control/maneuver_controller/hover_thrust_meter_max_vertical_speed").as_double();
            limits.min_steady = std::chrono::milliseconds(static_cast<int64_t>(std::llround(1000.0 *
                configuration_->GetParameter("/control/maneuver_controller/hover_thrust_meter_min_steady_s").as_double())));
            std::lock_guard<std::mutex> lock(hover_thrust_meter_mutex_);
            // iii-parameter-snapshot: /control/maneuver_controller/hover_thrust_meter_* read at every sample above; the meter applies them to this sample only
            hover_thrust_meter_.SetLimits(limits);
            hover_thrust_meter_.Add(now, thrust_up, speed, vertical_speed, free_flight);
            // PX4's own hover thrust in free flight, smoothed (time constant
            // 1 s); a gap over 0.5 s restarts it from the sample.
            const double denominator = 1.0 - static_cast<double>(msg->acceleration[2]) / 9.80665;
            const double px4_hover = denominator > 0.05 ? thrust_up / denominator : NAN;
            if (free_flight && std::isfinite(px4_hover) && px4_hover > 0.05 && px4_hover < 1.0 &&
                thrust_up >= HoverThrustMeter::kMinThrust) {
                if (!px4_free_flight_hover_ ||
                    now - px4_free_flight_hover_->measured_at > std::chrono::milliseconds(500)) {
                    px4_free_flight_hover_ = HoverThrustMeter::Estimate{px4_hover, now};
                } else {
                    const double dt = std::chrono::duration<double>(now - px4_free_flight_hover_->measured_at).count();
                    const double alpha = dt / (1.0 + dt);
                    px4_free_flight_hover_ = HoverThrustMeter::Estimate{
                        px4_free_flight_hover_->hover_thrust + alpha * (px4_hover - px4_free_flight_hover_->hover_thrust),
                        now};
                }
            }
        }
    );

    if (!odometry_callback_group_) {
        // Not added to the node's executor: startOdometryIngress() spins it.
        odometry_callback_group_ = node_->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive, false);
    }
    rclcpp::SubscriptionOptions odometry_options;
    odometry_options.callback_group = odometry_callback_group_;
    rclcpp::QoS odometry_qos{rclcpp::KeepLast{odometry_queue_depth_}};
    odometry_qos.transient_local();
    odometry_qos.best_effort();

    vehicle_odometry_sub_ = node_->create_subscription<px4_msgs::msg::VehicleOdometry>(
        "/fmu/out/vehicle_odometry",
        odometry_qos,
        [this, lifetime = callback_lifetime_.token()](const px4_msgs::msg::VehicleOdometry::SharedPtr msg) {
            const auto alive = lifetime.Enter();
            if (!alive.owns_lock()) return;
            if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::vehicle_odometry_sub_: Vehicle odometry received");
            ingestVehicleOdometry(*msg, node_->now());
            updateCombinedDroneAwarenessFromVehicleOdometry();
        },
        odometry_options
    );

    // The other half of the measured-odometry transaction: same group and
    // queue depth as the odometry ingress.
    vehicle_local_position_sub_ = node_->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        "/fmu/out/vehicle_local_position", odometry_qos,
        [this, lifetime = callback_lifetime_.token()](const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
            const auto alive = lifetime.Enter();
            if (!alive.owns_lock()) return;
            const uint64_t odometry_version = measured_odometry_version_.load();
            ingestVehicleLocalPosition(*msg, node_->now());
            if (measured_odometry_version_.load() != odometry_version &&
                vehicle_odometry_adapter_history_ &&
                !vehicle_odometry_adapter_history_->empty())
                updateCombinedDroneAwarenessFromVehicleOdometry();
        },
        odometry_options);
    startOdometryIngress();

    powerline_sub_ = node_->create_subscription<iii_drone_interfaces::msg::Powerline>(
        "/perception/pl_mapper/powerline",
        10,
        [this](const iii_drone_interfaces::msg::Powerline::SharedPtr msg) {
            if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::powerline_sub_: Powerline received");
            iii_drone::adapters::PowerlineAdapter adapter(*msg);
            powerline_estimate_.store(msg->estimate);
            powerline_adapter_history_->Store(adapter);
            updateCombinedDroneAwarenessFromPowerline();
        }
    );

	rclcpp::QoS gripper_sub_qos(rclcpp::KeepLast(1));
	gripper_sub_qos.best_effort();

    gripper_status_sub_ = node_->create_subscription<magnetic_charger_gripper_interfaces::msg::GripperStatus>(
        "/payload/charger_gripper/gripper_status",
        gripper_sub_qos,
        [this](const magnetic_charger_gripper_interfaces::msg::GripperStatus::SharedPtr msg) {
            if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::gripper_status_sub_: Gripper status received");
            iii_drone::adapters::GripperStatusAdapter adapter(*msg);
            const auto received_at = vehicle_now();
            {
                std::lock_guard<std::mutex> lock(gripper_evidence_mutex_);
                gripper_evidence_.OnStatus(
                    msg->gripper_status == magnetic_charger_gripper_interfaces::msg::GripperStatus::GRIPPER_STATUS_CLOSED,
                    received_at);
            }
            gripper_status_adapter_history_->Store(adapter);
            if (last_gripper_open_ != adapter.open() ||
                (*combined_drone_awareness_adapter_)->gripper_latched() != gripper_latched(received_at)) {
                last_gripper_open_ = adapter.open();
                updateCombinedDroneAwarenessFromGripperStatus();
            }
        }
    );

    // The charger/gripper node's commanded state: CLOSE arms the magnetic
    // gripper. A cable landing needs a fresh commanded CLOSE.
    gripper_commanded_sub_ = node_->create_subscription<magnetic_charger_gripper_interfaces::msg::GripperCommandState>(
        "/payload/charger_gripper/gripper_commanded",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
        [this](const magnetic_charger_gripper_interfaces::msg::GripperCommandState::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(gripper_evidence_mutex_);
            gripper_evidence_.OnCommanded(msg->command, vehicle_now());
        }
    );

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): Creating publish timer");
    publish_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(
            &CombinedDroneAwarenessHandler::publishMembers,
            this
        )
    );

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Start(): Started CombinedDroneAwarenessHandler");

    is_started_ = true;

}

void CombinedDroneAwarenessHandler::startOdometryIngress() {
    odometry_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    odometry_executor_->add_callback_group(
        odometry_callback_group_, node_->get_node_base_interface());
    odometry_thread_ = std::make_unique<iii_drone::utils::ExecutorThread>(
        node_->get_logger(), "CombinedDroneAwarenessHandler", "odometry ingress");
    odometry_thread_->Start(odometry_executor_);
}

void CombinedDroneAwarenessHandler::stopOdometryIngress() {
    if (!odometry_executor_) return;
    odometry_thread_->Stop();
    odometry_thread_.reset();
    odometry_executor_->remove_callback_group(odometry_callback_group_);
    odometry_executor_.reset();
}

void CombinedDroneAwarenessHandler::Stop() {

    if (!is_started_) {

        RCLCPP_ERROR(node_->get_logger(), "CombinedDroneAwarenessHandler::Stop(): CombinedDroneAwarenessHandler is already stopped");

        return;

    }

    is_started_ = false;

    // The ingress thread uses the awareness state reset below.
    stopOdometryIngress();

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Stop(): Stopping CombinedDroneAwarenessHandler");

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Stop(): Stopping publish timer");
    publish_timer_->cancel();
    publish_timer_.reset();
    publish_timer_ = nullptr;

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Stop(): Stopping subscribers");
    vehicle_status_sub_->clear_on_new_message_callback();
    vehicle_status_sub_.reset();
    vehicle_status_sub_ = nullptr;

    vehicle_odometry_sub_->clear_on_new_message_callback();
    vehicle_odometry_sub_.reset();
    vehicle_odometry_sub_ = nullptr;
    vehicle_local_position_sub_->clear_on_new_message_callback();
    vehicle_local_position_sub_.reset();
    vehicle_local_position_sub_ = nullptr;

    powerline_sub_->clear_on_new_message_callback();
    powerline_sub_.reset();
    powerline_sub_ = nullptr;

    gripper_status_sub_->clear_on_new_message_callback();
    gripper_status_sub_.reset();
    gripper_status_sub_ = nullptr;

    gripper_commanded_sub_.reset();

    vehicle_land_detected_sub_.reset();
    px4_land_state_.Store(std::nullopt);
    vehicle_local_position_setpoint_sub_.reset();
    px4_thrust_setpoint_.Store(std::nullopt);

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Stop(): Stopping combined_drone_awareness_pub_timer_");
    combined_drone_awareness_pub_timer_->cancel();
    combined_drone_awareness_pub_timer_.reset();
    combined_drone_awareness_pub_timer_ = nullptr;

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Stop(): Resetting combined_drone_awareness_adapter_");
    combined_drone_awareness_adapter_.reset();
    combined_drone_awareness_adapter_ = nullptr;

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Stop(): Stopping ground altitude estimate");

    {
        std::lock_guard<std::mutex> lock(ground_estimator_mutex_);
        ground_estimator_ = GroundAltitudeEstimator();
    }

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Stop(): Stopping Register Offboard Mode service");
    register_offboard_mode_srv_->clear_on_new_request_callback();
    register_offboard_mode_srv_.reset();
    register_offboard_mode_srv_ = nullptr;

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Stop(): Clearing histories and atomics");
    {
        std::lock_guard<std::mutex> lock(odometry_ingest_mutex_);
        latest_local_reset_.reset();
        verified_local_reset_.reset();
        pending_odometry_.reset();
        local_provenance_invalid_ = false;
        ++odometry_source_epoch_;
        position_epoch_ = 0;
    }
    vehicle_status_adapter_history_->clear();
    vehicle_status_adapter_history_.reset();
    vehicle_status_adapter_history_ = nullptr;

    vehicle_odometry_adapter_history_->clear();
    vehicle_odometry_adapter_history_.reset();
    vehicle_odometry_adapter_history_ = nullptr;

    powerline_adapter_history_->clear();
    powerline_adapter_history_.reset();
    powerline_adapter_history_ = nullptr;

    gripper_status_adapter_history_->clear();
    gripper_status_adapter_history_.reset();
    gripper_status_adapter_history_ = nullptr;

    ground_altitude_estimate_.reset();
    ground_altitude_estimate_ = nullptr;

    ground_altitude_estimate_amsl_.reset();
    ground_altitude_estimate_amsl_ = nullptr;

    target_adapter_.reset();
    target_adapter_ = nullptr;

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Stop(): Destroying tf_broadcaster_");
    tf_broadcaster_.reset();
    tf_broadcaster_ = nullptr;

    if (debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::Stop(): Stopped CombinedDroneAwarenessHandler");

}

iii_drone::control::State CombinedDroneAwarenessHandler::GetState() const {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::GetState(): Getting state");

    if (!state_available()) {
        return iii_drone::control::State();
    }

    return (*vehicle_odometry_adapter_history_)[0].ToState();

}

std::optional<MeasuredOdometrySnapshot>
CombinedDroneAwarenessHandler::GetMeasuredOdometry() const {
    return measured_odometry_.Load();
}

OdometryIngressDiagnostics
CombinedDroneAwarenessHandler::TryGetOdometryIngressDiagnostics() const {
    OdometryIngressDiagnostics result;
    std::unique_lock<std::mutex> lock(odometry_ingest_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
        result.busy = true;
        return result;
    }
    result.available = true;
    result.latest_available = latest_accepted_odometry_available_;
    result.latest_source_sample_timestamp_us = latest_accepted_source_sample_us_;
    result.latest_reset_counter = latest_accepted_reset_counter_;
    result.latest_receipt_ros_ns = latest_accepted_receipt_ros_ns_;
    result.latest_accepted_steady_ns = latest_accepted_steady_ns_;
    result.total_callbacks = odometry_ingress_total_callbacks_;
    result.history_count = odometry_ingress_count_;
    const size_t start = (odometry_ingress_next_ +
        OdometryIngressDiagnostics::history_capacity - odometry_ingress_count_) %
        OdometryIngressDiagnostics::history_capacity;
    for (size_t i = 0; i < odometry_ingress_count_; ++i) {
        result.history[i] = odometry_ingress_history_[
            (start + i) % OdometryIngressDiagnostics::history_capacity];
    }
    return result;
}

VehicleNavigationEvidence
CombinedDroneAwarenessHandler::GetVehicleNavigationEvidence() const {
    return vehicle_navigation_evidence_.Load();
}

bool iii_drone::control::IsOperatorNativeControl(
    const VehicleNavigationEvidence & navigation,
    std::chrono::steady_clock::time_point now
) {
    if (!navigation.latest) return false;
    const auto & latest = *navigation.latest;
    if (latest.source_timestamp_us == 0 || latest.nav_state_timestamp_us == 0 ||
        latest.receipt > now || now - latest.receipt > kVehicleNavigationFreshness ||
        latest.failsafe) return false;
    if (navigation.last_external &&
        navigation.last_external->source_timestamp_us == latest.source_timestamp_us) return false;
    const auto nav_state = latest.nav_state;
    return nav_state != px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD &&
        (nav_state < px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL1 ||
         nav_state > px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_EXTERNAL8);
}

double iii_drone::control::GroundAltitudeEstimateAmsl(
    double ground_altitude_estimate,
    float altitude_amsl,
    float altitude_local
) {
    // std::isfinite: NaN compares unequal to everything, NAN included.
    if (altitude_amsl == 0 || !std::isfinite(altitude_amsl) || !std::isfinite(altitude_local)) {
        return NAN;
    }
    const float diff = altitude_amsl - altitude_local;
    return ground_altitude_estimate + diff;
}

std::chrono::steady_clock::time_point CombinedDroneAwarenessHandler::vehicle_now() const {
    return iii_drone::utils::VehicleNow(node_->get_clock());
}

bool CombinedDroneAwarenessHandler::OperatorNativeControl() const {
    return IsOperatorNativeControl(
        vehicle_navigation_evidence_.Load(), vehicle_now());
}

VehicleNavigationEvidence CombinedDroneAwarenessHandler::AdvanceVehicleNavigation(
    VehicleNavigationEvidence previous,
    const px4_msgs::msg::VehicleStatus & status,
    std::chrono::steady_clock::time_point receipt,
    bool external_mode
) {
    const auto reset = [&previous]() {
        previous.latest.reset();
        previous.last_external.reset();
        ++previous.source_epoch;
        return previous;
    };
    if (status.timestamp == 0 || status.nav_state_timestamp > status.timestamp ||
        (status.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER &&
         status.nav_state_timestamp == 0)) return reset();
    if (previous.latest) {
        if (status.timestamp < previous.latest->source_timestamp_us ||
            status.nav_state_timestamp < previous.latest->nav_state_timestamp_us) {
            return reset();
        }
        if (status.timestamp == previous.latest->source_timestamp_us) {
            // Identical source samples never refresh receipt. A changed nav
            // state at the same source stamp is not valid causal evidence.
            if (status.nav_state != previous.latest->nav_state ||
                status.nav_state_timestamp != previous.latest->nav_state_timestamp_us) {
                return reset();
            }
            return previous;
        }
    }
    VehicleNavigationSample sample{
        status.timestamp, status.nav_state_timestamp, status.nav_state,
        status.failsafe, receipt};
    previous.latest = sample;
    if (external_mode) previous.last_external = sample;
    return previous;
}

std::optional<MeasuredOdometrySnapshot>
CombinedDroneAwarenessHandler::AdvanceMeasuredOdometry(
    std::optional<MeasuredOdometrySnapshot> previous,
    const iii_drone::adapters::px4::VehicleOdometryAdapter & adapter,
    uint64_t source_sample_timestamp_us,
    const rclcpp::Time & receipt_stamp
) {
    if (previous && previous->reset_counter == adapter.reset_counter() &&
        source_sample_timestamp_us <= previous->source_sample_timestamp_us) {
        return previous;
    }
    return MeasuredOdometrySnapshot{
        adapter.ToState(), receipt_stamp, source_sample_timestamp_us,
        adapter.reset_counter(),
        PositionContinuityIdentity{0, 0, adapter.reset_counter(), false}
    };
}

bool CombinedDroneAwarenessHandler::state_available() const {

    return vehicle_status_adapter_history_ &&
        vehicle_odometry_adapter_history_ &&
        !vehicle_status_adapter_history_->empty() &&
        !vehicle_odometry_adapter_history_->empty();

}

bool CombinedDroneAwarenessHandler::samePositionBasis(
    const LocalResetMetadata & before, const LocalResetMetadata & after) {
    return after.xy == before.xy && after.z == before.z &&
        after.vxy == before.vxy && after.vz == before.vz &&
        after.xy_global == before.xy_global &&
        after.z_global == before.z_global &&
        after.origin_timestamp_us == before.origin_timestamp_us &&
        after.origin_lat == before.origin_lat &&
        after.origin_lon == before.origin_lon &&
        after.origin_alt == before.origin_alt;
}

bool CombinedDroneAwarenessHandler::headingOnly(
    const LocalResetMetadata & before, const LocalResetMetadata & after) {
    return after.heading == static_cast<uint8_t>(before.heading + 1) &&
        after.source_sample_us > before.source_sample_us &&
        after.source_sample_us - before.source_sample_us <= 250'000 &&
        after.receipt.get_clock_type() == before.receipt.get_clock_type() &&
        (after.receipt - before.receipt).seconds() >= 0.0 &&
        (after.receipt - before.receipt).seconds() <= 0.25 &&
        samePositionBasis(before, after);
}

bool CombinedDroneAwarenessHandler::metadataMatches(
    const LocalResetMetadata & metadata,
    const px4_msgs::msg::VehicleOdometry & message,
    const rclcpp::Time & receipt) const {
    if (message.pose_frame != px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED ||
        message.velocity_frame != px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED ||
        metadata.aggregate() != message.reset_counter ||
        message.timestamp_sample == 0 || metadata.source_sample_us == 0 ||
        receipt.get_clock_type() != metadata.receipt.get_clock_type()) return false;
    constexpr uint64_t max_source_gap_us = 250'000;
    const uint64_t gap = metadata.source_sample_us > message.timestamp_sample
        ? metadata.source_sample_us - message.timestamp_sample
        : message.timestamp_sample - metadata.source_sample_us;
    return gap <= max_source_gap_us &&
        std::abs((receipt - metadata.receipt).seconds()) <= 0.25;
}

void CombinedDroneAwarenessHandler::logResetClassification(
    bool heading_only, const char * context, uint8_t from_counter, uint8_t to_counter,
    uint64_t odometry_source_us, uint64_t local_source_us,
    uint64_t prior_local_source_us) const {
    // A qualified heading-only reset is a normal PX4 event that Core handles
    // continuously; only a position-continuity fault is a warning.
    char text[256];
    std::snprintf(text, sizeof(text),
        "PX4 odometry reset %u->%u classified %s%s (odometry_source_us=%llu local_source_us=%llu prior_local_source_us=%llu)",
        static_cast<unsigned>(from_counter), static_cast<unsigned>(to_counter),
        heading_only ? "heading-only position-continuous" : "position-continuity fault",
        context, static_cast<unsigned long long>(odometry_source_us),
        static_cast<unsigned long long>(local_source_us),
        static_cast<unsigned long long>(prior_local_source_us));
    // PX4 re-initialises its position estimate on touchdown/disarm; with the
    // vehicle disarmed no command depends on the fenced epoch, so that is a
    // normal event too. Airborne position faults stay warnings.
    const bool disarmed = vehicle_status_adapter_history_ &&
        !vehicle_status_adapter_history_->empty() &&
        (*vehicle_status_adapter_history_)[0].arming_state() !=
            iii_drone::adapters::px4::ARMING_STATE_ARMED;
    if (heading_only || disarmed) {
        RCLCPP_INFO(node_->get_logger(), "%s%s", text, disarmed && !heading_only ? " while disarmed" : "");
    } else {
        RCLCPP_WARN(node_->get_logger(), "%s", text);
    }
}

bool CombinedDroneAwarenessHandler::isolatedOdometryStampRegression(
    const MeasuredOdometrySnapshot & previous,
    const px4_msgs::msg::VehicleOdometry & message,
    const rclcpp::Time & receipt) const {
    if (message.reset_counter != previous.reset_counter ||
        !previous.position_continuity.source_qualified ||
        pending_odometry_ || local_provenance_invalid_ ||
        !latest_local_reset_ || !verified_local_reset_ ||
        latest_local_reset_->aggregate() != previous.reset_counter ||
        !samePositionBasis(*verified_local_reset_, *latest_local_reset_) ||
        receipt.get_clock_type() != previous.receipt_stamp.get_clock_type() ||
        receipt.get_clock_type() != latest_local_reset_->receipt.get_clock_type()) return false;
    const double since_accepted = (receipt - previous.receipt_stamp).seconds();
    const double since_metadata = (receipt - latest_local_reset_->receipt).seconds();
    return since_accepted >= 0.0 && since_accepted <= 0.25 &&
        since_metadata >= 0.0 && since_metadata <= 0.25;
}

bool CombinedDroneAwarenessHandler::isolatedLocalStampRegression(
    const LocalResetMetadata & metadata) const {
    const auto current = measured_odometry_.Load();
    if (!current || !latest_local_reset_ || pending_odometry_ ||
        !current->position_continuity.source_qualified ||
        current->reset_counter != metadata.aggregate() ||
        metadata.aggregate() != latest_local_reset_->aggregate() ||
        metadata.heading != latest_local_reset_->heading ||
        !samePositionBasis(*latest_local_reset_, metadata) ||
        metadata.receipt.get_clock_type() != latest_local_reset_->receipt.get_clock_type()) return false;
    const double since_metadata = (metadata.receipt - latest_local_reset_->receipt).seconds();
    return since_metadata >= 0.0 && since_metadata <= 0.25;
}

void CombinedDroneAwarenessHandler::acceptMeasuredOdometry(
    const px4_msgs::msg::VehicleOdometry & message,
    const rclcpp::Time & receipt, bool qualified, bool new_position_epoch,
    bool force_source_fault) {
    if (new_position_epoch) ++position_epoch_;
    iii_drone::adapters::px4::VehicleOdometryAdapter adapter(message);
    auto snapshot = force_source_fault
        ? std::optional<MeasuredOdometrySnapshot>(MeasuredOdometrySnapshot{
            adapter.ToState(), receipt, message.timestamp_sample,
            message.reset_counter,
            PositionContinuityIdentity{odometry_source_epoch_, position_epoch_,
                                       message.reset_counter, false}})
        : AdvanceMeasuredOdometry(measured_odometry_.Load(), adapter,
            message.timestamp_sample, receipt);
    if (!snapshot || snapshot->source_sample_timestamp_us != message.timestamp_sample) return;
    snapshot->position_continuity = PositionContinuityIdentity{
        odometry_source_epoch_, position_epoch_, message.reset_counter, qualified};
    vehicle_odometry_adapter_history_->Store(adapter);
    measured_odometry_.Store(snapshot);
    ++measured_odometry_version_;
    ++accepted_odometry_samples_;
    latest_accepted_odometry_available_ = true;
    latest_accepted_source_sample_us_ = message.timestamp_sample;
    latest_accepted_reset_counter_ = message.reset_counter;
    latest_accepted_receipt_ros_ns_ = receipt.nanoseconds();
    latest_accepted_steady_ns_ = steadyNowNs();
}

void CombinedDroneAwarenessHandler::ingestVehicleOdometry(
    const px4_msgs::msg::VehicleOdometry & message, const rclcpp::Time & receipt) {
    const int64_t callback_entry_ns = steadyNowNs();
    std::lock_guard<std::mutex> lock(odometry_ingest_mutex_);
    const int64_t lock_acquired_ns = steadyNowNs();
    const uint64_t accepted_before = accepted_odometry_samples_;
    const bool pending_before = pending_odometry_.has_value();
    const auto record_ingress = onScopeExit([&] {
        OdometryIngressEvent event;
        event.source_sample_timestamp_us = message.timestamp_sample;
        event.callback_receipt_ros_ns = receipt.nanoseconds();
        event.callback_entry_steady_ns = callback_entry_ns;
        event.lock_acquired_steady_ns = lock_acquired_ns;
        event.completed_steady_ns = steadyNowNs();
        event.accepted = accepted_odometry_samples_ != accepted_before;
        event.accepted_steady_ns = event.accepted ? latest_accepted_steady_ns_ : 0;
        event.reset_counter = message.reset_counter;
        event.pending_before = pending_before;
        event.pending_after = pending_odometry_.has_value();
        odometry_ingress_history_[odometry_ingress_next_] = event;
        odometry_ingress_next_ = (odometry_ingress_next_ + 1) %
            OdometryIngressDiagnostics::history_capacity;
        odometry_ingress_count_ = std::min(odometry_ingress_count_ + 1,
            OdometryIngressDiagnostics::history_capacity);
        ++odometry_ingress_total_callbacks_;
    });
    const auto previous = measured_odometry_.Load();
    if (message.timestamp_sample == 0) return;
    if (message.pose_frame != px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED ||
        message.velocity_frame != px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED) {
        ++odometry_source_epoch_;
        ++position_epoch_;
        latest_local_reset_.reset();
        verified_local_reset_.reset();
        pending_odometry_.reset();
        acceptMeasuredOdometry(message, receipt, false, false, true);
        return;
    }
    if (previous && message.timestamp_sample < previous->source_sample_timestamp_us &&
        isolatedOdometryStampRegression(*previous, message, receipt)) {
        ++discarded_stamp_regressions_;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
            "Discarded isolated PX4 odometry timestamp regression (raw_reset=%u odometry_source_us=%llu retained_source_us=%llu discarded_total=%llu)",
            static_cast<unsigned>(message.reset_counter),
            static_cast<unsigned long long>(message.timestamp_sample),
            static_cast<unsigned long long>(previous->source_sample_timestamp_us),
            static_cast<unsigned long long>(discarded_stamp_regressions_));
        return;
    }
    if (previous && message.timestamp_sample < previous->source_sample_timestamp_us) {
        ++odometry_source_epoch_;
        ++position_epoch_;
        latest_local_reset_.reset();
        verified_local_reset_.reset();
        pending_odometry_.reset();
        acceptMeasuredOdometry(message, receipt, false, false, true);
        return;
    }
    if (previous && message.timestamp_sample == previous->source_sample_timestamp_us) {
        if (message.reset_counter != previous->reset_counter) {
            ++odometry_source_epoch_;
            ++position_epoch_;
            latest_local_reset_.reset();
            verified_local_reset_.reset();
            acceptMeasuredOdometry(message, receipt, false, false, true);
        }
        return;
    }
    if (pending_odometry_) {
        if (message.timestamp_sample <= pending_odometry_->message.timestamp_sample &&
            message.reset_counter == pending_odometry_->message.reset_counter) return;
        if (message.reset_counter == previous->reset_counter) return;
        if (message.reset_counter != pending_odometry_->message.reset_counter) {
            ++position_epoch_;
            pending_odometry_.reset();
            verified_local_reset_.reset();
            acceptMeasuredOdometry(message, receipt, false, false);
            return;
        }
    }
    if (!previous || message.reset_counter == previous->reset_counter) {
        const bool qualified = latest_local_reset_ &&
            metadataMatches(*latest_local_reset_, message, receipt) &&
            (!verified_local_reset_ ||
             latest_local_reset_->source_sample_us >= verified_local_reset_->source_sample_us);
        if (qualified && verified_local_reset_ &&
            !samePositionBasis(*verified_local_reset_, *latest_local_reset_))
            ++position_epoch_;
        if (qualified) verified_local_reset_ = latest_local_reset_;
        acceptMeasuredOdometry(message, receipt,
            qualified || (previous && previous->position_continuity.source_qualified), false);
        return;
    }
    if (latest_local_reset_ && verified_local_reset_ &&
        previous->position_continuity.source_qualified &&
        metadataMatches(*latest_local_reset_, message, receipt)) {
        const bool heading_only = headingOnly(*verified_local_reset_, *latest_local_reset_) &&
            message.reset_counter == static_cast<uint8_t>(previous->reset_counter + 1);
        logResetClassification(heading_only, "",
            previous->reset_counter, message.reset_counter, message.timestamp_sample,
            latest_local_reset_->source_sample_us, verified_local_reset_->source_sample_us);
        acceptMeasuredOdometry(message, receipt, heading_only, !heading_only);
        verified_local_reset_ = latest_local_reset_;
        pending_odometry_.reset();
        return;
    }
    // Wait for reordered metadata without refreshing the accepted sample.
    // If none arrives, its original receipt expires under the existing guard.
    if (!pending_odometry_) {
        // Transient: the matching local-position record normally follows
        // within one DDS reorder window; expiry is fenced by freshness.
        RCLCPP_INFO(node_->get_logger(),
            "PX4 odometry reset %u->%u awaiting source-qualified local-position metadata (odometry_source_us=%llu prior_source_us=%llu)",
            static_cast<unsigned>(previous->reset_counter),
            static_cast<unsigned>(message.reset_counter),
            static_cast<unsigned long long>(message.timestamp_sample),
            static_cast<unsigned long long>(previous->source_sample_timestamp_us));
    }
    pending_odometry_ = PendingOdometry{message, receipt};
}

void CombinedDroneAwarenessHandler::ingestVehicleLocalPosition(
    const px4_msgs::msg::VehicleLocalPosition & message,
    const rclcpp::Time & receipt) {
    std::lock_guard<std::mutex> lock(odometry_ingest_mutex_);
    local_reference_altitude_amsl_.store(
        message.z_global && message.ref_timestamp != 0 && std::isfinite(message.ref_alt)
            ? static_cast<double>(message.ref_alt)
            : std::numeric_limits<double>::quiet_NaN());
    if (message.timestamp_sample == 0 || message.ref_timestamp == 0 ||
        !message.xy_global || !message.z_global ||
        !message.xy_valid || !message.z_valid ||
        !message.v_xy_valid || !message.v_z_valid ||
        (message.xy_global && (!std::isfinite(message.ref_lat) ||
                               !std::isfinite(message.ref_lon))) ||
        (message.z_global && !std::isfinite(message.ref_alt))) {
        const auto current = measured_odometry_.Load();
        if (current && !local_provenance_invalid_) {
            ++odometry_source_epoch_;
            ++position_epoch_;
            auto invalidated = *current;
            invalidated.position_continuity = PositionContinuityIdentity{
                odometry_source_epoch_, position_epoch_, current->reset_counter, false};
            measured_odometry_.Store(invalidated); // original receipt/sample remain authoritative
            ++measured_odometry_version_;
            if (local_provenance_was_valid_) {
                RCLCPP_WARN(node_->get_logger(),
                    "PX4 local-position reset provenance became invalid (raw_reset=%u odometry_source_us=%llu local_source_us=%llu)",
                    static_cast<unsigned>(current->reset_counter),
                    static_cast<unsigned long long>(current->source_sample_timestamp_us),
                    static_cast<unsigned long long>(message.timestamp_sample));
            } else {
                // Estimator start-up, e.g. without GPS: odometry is valid
                // before PX4 has its global origin (external vision sets it).
                RCLCPP_INFO(node_->get_logger(),
                    "PX4 local position has no valid global provenance yet (raw_reset=%u odometry_source_us=%llu local_source_us=%llu)",
                    static_cast<unsigned>(current->reset_counter),
                    static_cast<unsigned long long>(current->source_sample_timestamp_us),
                    static_cast<unsigned long long>(message.timestamp_sample));
            }
        }
        latest_local_reset_.reset();
        verified_local_reset_.reset();
        pending_odometry_.reset();
        local_provenance_invalid_ = true;
        local_provenance_valid_since_us_.reset();
        return;
    }
    local_provenance_invalid_ = false;
    // Settled once it has held for 2 s: the estimator's own start-up toggles
    // it within its first seconds.
    if (!local_provenance_valid_since_us_) local_provenance_valid_since_us_ = message.timestamp_sample;
    if (message.timestamp_sample - *local_provenance_valid_since_us_ >= 2'000'000) {
        local_provenance_was_valid_ = true;
    }
    LocalResetMetadata metadata;
    metadata.source_sample_us = message.timestamp_sample;
    metadata.receipt = receipt;
    metadata.xy = message.xy_reset_counter;
    metadata.z = message.z_reset_counter;
    metadata.vxy = message.vxy_reset_counter;
    metadata.vz = message.vz_reset_counter;
    metadata.heading = message.heading_reset_counter;
    metadata.xy_global = message.xy_global;
    metadata.z_global = message.z_global;
    metadata.origin_timestamp_us = message.ref_timestamp;
    metadata.origin_lat = message.ref_lat;
    metadata.origin_lon = message.ref_lon;
    metadata.origin_alt = message.ref_alt;
    if (latest_local_reset_ &&
        metadata.source_sample_us <= latest_local_reset_->source_sample_us) {
        if (metadata.source_sample_us < latest_local_reset_->source_sample_us) {
            if (latest_local_reset_->source_sample_us - metadata.source_sample_us <= 250'000)
                return; // DDS reorder, never refresh provenance.
            if (isolatedLocalStampRegression(metadata)) {
                ++discarded_stamp_regressions_;
                RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                    "Discarded isolated PX4 local-position timestamp regression (aggregate_reset=%u local_source_us=%llu retained_source_us=%llu discarded_total=%llu)",
                    static_cast<unsigned>(metadata.aggregate()),
                    static_cast<unsigned long long>(metadata.source_sample_us),
                    static_cast<unsigned long long>(latest_local_reset_->source_sample_us),
                    static_cast<unsigned long long>(discarded_stamp_regressions_));
                return; // Trusted metadata and its original receipt stay authoritative.
            }
            ++odometry_source_epoch_;
            ++position_epoch_;
            verified_local_reset_.reset();
            latest_local_reset_.reset();
            auto current = measured_odometry_.Load();
            if (current) {
                current->position_continuity.source_epoch = odometry_source_epoch_;
                current->position_continuity.position_epoch = position_epoch_;
                current->position_continuity.source_qualified = false;
                measured_odometry_.Store(current);
                ++measured_odometry_version_;
            }
            return;
        }
        if (metadata.aggregate() != latest_local_reset_->aggregate() ||
            metadata.heading != latest_local_reset_->heading ||
            !samePositionBasis(metadata, *latest_local_reset_)) {
            ++odometry_source_epoch_;
            ++position_epoch_;
            verified_local_reset_.reset();
            latest_local_reset_.reset();
            auto current = measured_odometry_.Load();
            if (current) {
                current->position_continuity.source_epoch = odometry_source_epoch_;
                current->position_continuity.position_epoch = position_epoch_;
                current->position_continuity.source_qualified = false;
                measured_odometry_.Store(current);
                ++measured_odometry_version_;
            }
        }
        return;
    }
    latest_local_reset_ = metadata;
    if (pending_odometry_ &&
        metadataMatches(metadata, pending_odometry_->message,
            pending_odometry_->receipt)) {
        const auto previous = measured_odometry_.Load();
        const bool heading_only = previous && verified_local_reset_ &&
            previous->position_continuity.source_qualified &&
            headingOnly(*verified_local_reset_, metadata) &&
            pending_odometry_->message.reset_counter ==
                static_cast<uint8_t>(previous->reset_counter + 1);
        logResetClassification(heading_only, " after DDS reorder",
            previous ? previous->reset_counter : 0U,
            pending_odometry_->message.reset_counter,
            pending_odometry_->message.timestamp_sample, metadata.source_sample_us,
            verified_local_reset_ ? verified_local_reset_->source_sample_us : 0);
        acceptMeasuredOdometry(pending_odometry_->message,
            pending_odometry_->receipt, heading_only, !heading_only);
        verified_local_reset_ = metadata;
        pending_odometry_.reset();
        return;
    }
    const auto current = measured_odometry_.Load();
    const uint64_t source_gap = current
        ? (metadata.source_sample_us > current->source_sample_timestamp_us
            ? metadata.source_sample_us - current->source_sample_timestamp_us
            : current->source_sample_timestamp_us - metadata.source_sample_us)
        : 0;
    if (current && metadata.aggregate() == current->reset_counter &&
        source_gap <= 250'000 &&
        std::abs((receipt - current->receipt_stamp).seconds()) <= 0.25) {
        auto qualified = *current;
        if (verified_local_reset_ &&
            !samePositionBasis(*verified_local_reset_, metadata)) {
            ++position_epoch_;
        }
        qualified.position_continuity = PositionContinuityIdentity{
            odometry_source_epoch_, position_epoch_, current->reset_counter, true};
        const auto & before = current->position_continuity;
        const auto & after = qualified.position_continuity;
        // Most local-position messages re-qualify an already qualified sample.
        if (before.source_epoch != after.source_epoch ||
            before.position_epoch != after.position_epoch ||
            before.raw_reset_counter != after.raw_reset_counter ||
            before.source_qualified != after.source_qualified) {
            measured_odometry_.Store(qualified); // receipt and sample identity are unchanged.
            ++measured_odometry_version_;
        }
        verified_local_reset_ = metadata;
    }
}

iii_drone::control::State CombinedDroneAwarenessHandler::ComputeTargetState(const iii_drone::adapters::TargetAdapter & target_adapter) const {

    transform_matrix_t target_transform = ComputeTargetTransform(target_adapter);

    // RCLCPP_DEBUG(
    //     node_->get_logger(),
    //     "Target adapter id: %d",
    //     target_adapter.target_id()
    // );

    // RCLCPP_DEBUG(
    //     node_->get_logger(),
    //     "Target adapter type: %d",
    //     target_adapter.target_type()
    // );

    // RCLCPP_DEBUG(
    //     node_->get_logger(),
    //     "Target adapter transform:\n%f, %f, %f, %f\n%f, %f, %f, %f\n%f, %f, %f, %f\n%f, %f, %f, %f",
    //     target_adapter.target_transform()(0, 0),
    //     target_adapter.target_transform()(0, 1),
    //     target_adapter.target_transform()(0, 2),
    //     target_adapter.target_transform()(0, 3),
    //     target_adapter.target_transform()(1, 0),
    //     target_adapter.target_transform()(1, 1),
    //     target_adapter.target_transform()(1, 2),
    //     target_adapter.target_transform()(1, 3),
    //     target_adapter.target_transform()(2, 0),
    //     target_adapter.target_transform()(2, 1),
    //     target_adapter.target_transform()(2, 2),
    //     target_adapter.target_transform()(2, 3),
    //     target_adapter.target_transform()(3, 0),
    //     target_adapter.target_transform()(3, 1),
    //     target_adapter.target_transform()(3, 2),
    //     target_adapter.target_transform()(3, 3)
    // );

    // RCLCPP_DEBUG(
    //     node_->get_logger(),
    //     "Target transform:\n%f, %f, %f, %f\n%f, %f, %f, %f\n%f, %f, %f, %f\n%f, %f, %f, %f",
    //     target_transform(0, 0),
    //     target_transform(0, 1),
    //     target_transform(0, 2),
    //     target_transform(0, 3),
    //     target_transform(1, 0),
    //     target_transform(1, 1),
    //     target_transform(1, 2),
    //     target_transform(1, 3),
    //     target_transform(2, 0),
    //     target_transform(2, 1),
    //     target_transform(2, 2),
    //     target_transform(2, 3),
    //     target_transform(3, 0),
    //     target_transform(3, 1),
    //     target_transform(3, 2),
    //     target_transform(3, 3)
    // );

    return State(
        target_transform.block<3, 1>(0, 3),
        vector_t::Zero(),
        matToQuat(target_transform.block<3, 3>(0, 0)),
        vector_t::Zero()
    );

}

iii_drone::types::transform_matrix_t CombinedDroneAwarenessHandler::ComputeTargetTransform(const iii_drone::adapters::TargetAdapter & target_adapter) const {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::ComputeTargetTransform(): Computing target transform");

    iii_drone::control::Reference reference;

    if (target_adapter.target_type() == iii_drone::adapters::TARGET_TYPE_CABLE) {

        iii_drone::adapters::PowerlineAdapter powerline_adapter = (*powerline_adapter_history_)[0];

        iii_drone::adapters::SingleLineAdapter target_line;

        try {

            target_line = powerline_adapter.GetLine(target_adapter.target_id());

        } catch (std::runtime_error & e) {

            if (debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::ComputeTargetTransform: target line with id %d not found", target_adapter.target_id());

            throw std::runtime_error("CombinedDroneAwarenessHandler::ComputeTargetTransform(): target line with id " + std::to_string(target_adapter.target_id()) + " not found");
        }

        geometry_msgs::msg::PoseStamped target_object_pose_stamped = target_line.ToPoseStampedMsg();

        geometry_msgs::msg::PoseStamped target_object_pose_stamped_world;

        try {

            // Powerline detections can be stamped before the matching drone TF has
            // reached this buffer. Use the latest available transform here; this
            // function runs in the setpoint reference path and must not block.
            target_object_pose_stamped.header.stamp = builtin_interfaces::msg::Time();
            target_object_pose_stamped_world = tf_buffer_->transform(
                target_object_pose_stamped,
                configuration_->GetParameter("/tf/world_frame_id").as_string()
            );

        } catch (tf2::TransformException & e) {

            if (debug_) RCLCPP_DEBUG(
                node_->get_logger(),
                "CombinedDroneAwarenessHandler::ComputeTargetTransform: could not transform target object pose to world frame: %s",
                e.what()
            );

            throw std::runtime_error("CombinedDroneAwarenessHandler::ComputeTargetTransform(): could not transform target object pose to world frame: " + std::string(e.what()));

        }

        // RCLCPP_DEBUG(
        //     node_->get_logger(),
        //     "CombinedDroneAwarenessHandler::ComputeTargetTransform: target object pose in world frame: %f, %f, %f, %f, %f, %f, %f",
        //     target_object_pose_stamped_world.pose.position.x,
        //     target_object_pose_stamped_world.pose.position.y,
        //     target_object_pose_stamped_world.pose.position.z,
        //     target_object_pose_stamped_world.pose.orientation.w,
        //     target_object_pose_stamped_world.pose.orientation.x,
        //     target_object_pose_stamped_world.pose.orientation.y,
        //     target_object_pose_stamped_world.pose.orientation.z
        // );

        iii_drone::types::transform_matrix_t ref_T_c = target_adapter.target_transform();
        iii_drone::types::pose_t w_T_c_pose = poseFromPoseMsg(target_object_pose_stamped_world.pose);
        iii_drone::types::transform_matrix_t w_T_c = createTransformMatrix(
            w_T_c_pose.position,
            w_T_c_pose.orientation
        );
        const std::string target_reference_frame_id = target_adapter.reference_frame_id();
        iii_drone::types::transform_matrix_t w_T_d = ComposeObjectTargetTransform(w_T_c, target_adapter);

        if (debug_) {
            RCLCPP_DEBUG_THROTTLE(
                node_->get_logger(),
                *node_->get_clock(),
                1000,
                "CombinedDroneAwarenessHandler::ComputeTargetTransform(): target_id=%d line_world=[%.3f, %.3f, %.3f] reference_frame=%s target_transform_translation=[%.3f, %.3f, %.3f] drone_target_world=[%.3f, %.3f, %.3f]",
                target_adapter.target_id(),
                w_T_c(0, 3),
                w_T_c(1, 3),
                w_T_c(2, 3),
                target_reference_frame_id.c_str(),
                ref_T_c(0, 3),
                ref_T_c(1, 3),
                ref_T_c(2, 3),
                w_T_d(0, 3),
                w_T_d(1, 3),
                w_T_d(2, 3)
            );
        }

        return w_T_d;

    } else {

        std::string msg = "CombinedDroneAwarenessHandler::ComputeTargetTransform(): target type " + std::to_string(target_adapter.target_type()) + " not implemented";

        throw std::runtime_error(msg);

    }
}

std::optional<std::string> CombinedDroneAwarenessHandler::ObjectTargetFrameRefusal(
    const iii_drone::adapters::TargetAdapter & target_adapter
) const {

    const std::string drone_frame_id = configuration_->GetParameter("/tf/drone_frame_id").as_string();
    // No frame given: the drone frame (the default of every target source).
    const std::string reference_frame_id = target_adapter.reference_frame_id().empty()
        ? drone_frame_id : target_adapter.reference_frame_id();

    // The reference frame's TF ancestors, nearest first (bounded: a TF tree
    // is shallow, and a loop must not hang the reference path).
    std::vector<std::string> parent_chain;
    {
        std::string frame = reference_frame_id;
        std::string parent;
        for (int depth = 0; depth < 16 && tf_buffer_->_getParent(frame, tf2::TimePointZero, parent); ++depth) {
            parent_chain.push_back(parent);
            frame = parent;
        }
    }

    return iii_drone::control::ObjectTargetFrameRefusal(reference_frame_id, parent_chain, drone_frame_id);

}

iii_drone::types::transform_matrix_t CombinedDroneAwarenessHandler::ComposeObjectTargetTransform(
    const iii_drone::types::transform_matrix_t & w_T_c,
    const iii_drone::adapters::TargetAdapter & target_adapter
) const {

    if (const auto refusal = ObjectTargetFrameRefusal(target_adapter)) {
        throw std::runtime_error(*refusal);
    }

    const std::string drone_frame_id = configuration_->GetParameter("/tf/drone_frame_id").as_string();
    const std::string reference_frame_id = target_adapter.reference_frame_id().empty()
        ? drone_frame_id : target_adapter.reference_frame_id();

    iii_drone::types::transform_matrix_t ref_T_drone = iii_drone::types::transform_matrix_t::Identity();
    if (reference_frame_id != drone_frame_id) {
        try {
            // A fixed body offset (static TF), not the drone's pose.
            ref_T_drone = transformMatrixFromTransformMsg(tf_buffer_->lookupTransform(
                reference_frame_id, drone_frame_id, tf2::TimePointZero).transform);
        } catch (const tf2::TransformException & e) {
            throw std::runtime_error(
                "object target reference frame '" + reference_frame_id + "': no transform to the drone frame: " +
                std::string(e.what()));
        }
    }

    return ObjectTargetDroneTransform(w_T_c, target_adapter.target_transform(), ref_T_drone);

}

iii_drone::types::pose_t CombinedDroneAwarenessHandler::GetPoseOfTarget(const iii_drone::adapters::TargetAdapter & target_adapter) const {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::GetPoseOfTarget(): Getting the pose of the target");

    iii_drone::types::pose_t pose;

    if (target_adapter.target_type() == iii_drone::adapters::TARGET_TYPE_CABLE) {

        iii_drone::adapters::PowerlineAdapter powerline_adapter = (*powerline_adapter_history_)[0];

        iii_drone::adapters::SingleLineAdapter target_line;

        try {

            target_line = powerline_adapter.GetLine(target_adapter.target_id());

        } catch (std::runtime_error & e) {

            throw std::runtime_error("CombinedDroneAwarenessHandler::GetPoseOfTarget(): target line with id " + std::to_string(target_adapter.target_id()) + " not found");
        }

        geometry_msgs::msg::PoseStamped target_object_pose_stamped = target_line.ToPoseStampedMsg();

        geometry_msgs::msg::PoseStamped target_object_pose_stamped_world;
        try {
            target_object_pose_stamped_world = tf_buffer_->transform(
                target_object_pose_stamped,
                configuration_->GetParameter("/tf/world_frame_id").as_string()
            );
        } catch (tf2::TransformException & e) {
            target_object_pose_stamped.header.stamp = builtin_interfaces::msg::Time();
            target_object_pose_stamped_world = tf_buffer_->transform(
                target_object_pose_stamped,
                configuration_->GetParameter("/tf/world_frame_id").as_string()
            );
        }

        pose = poseFromPoseMsg(target_object_pose_stamped_world.pose);

    } else {

        throw std::runtime_error("CombinedDroneAwarenessHandler::GetPoseOfTarget(): target type not implemented");

    }

    return pose;

}

iii_drone::adapters::PowerlineAdapter CombinedDroneAwarenessHandler::GetPowerlineAdapter() const {

    if (powerline_adapter_history_->empty()) {
        throw std::runtime_error("CombinedDroneAwarenessHandler::GetPowerlineAdapter(): no powerline available");
    }

    return (*powerline_adapter_history_)[0];

}

void CombinedDroneAwarenessHandler::SetTarget(iii_drone::adapters::TargetAdapter target_adapter) {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::SetTarget(): Setting target");
    
    if (target_adapter.target_type() != iii_drone::adapters::TARGET_TYPE_CABLE) {
        
        throw std::runtime_error("CombinedDroneAwarenessHandler::SetTarget: target type not implemented");

    }

    target_adapter_->Store(target_adapter);

    updateCombinedDroneAwarenessFromTarget();

}

void CombinedDroneAwarenessHandler::ClearTarget() {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::ClearTarget(): Clearing target");

    target_adapter_->Store(TargetAdapter());

    updateCombinedDroneAwarenessFromTarget();

}

const CombinedDroneAwarenessAdapter CombinedDroneAwarenessHandler::adapter() const {
    return *combined_drone_awareness_adapter_;
}

bool CombinedDroneAwarenessHandler::armed() const {
    return (*combined_drone_awareness_adapter_)->armed();
}

bool CombinedDroneAwarenessHandler::offboard() const {
    return (*combined_drone_awareness_adapter_)->offboard();
}

bool CombinedDroneAwarenessHandler::has_target() const {
    return (*combined_drone_awareness_adapter_)->has_target();
}

bool CombinedDroneAwarenessHandler::target_position_known() const {
    return (*combined_drone_awareness_adapter_)->target_position_known();
}

TargetAdapter CombinedDroneAwarenessHandler::target_adapter() const {
    return target_adapter_->Load();
}

bool CombinedDroneAwarenessHandler::on_ground() const {
    return (*combined_drone_awareness_adapter_)->on_ground();
}

bool CombinedDroneAwarenessHandler::on_cable() const {
    return (*combined_drone_awareness_adapter_)->on_cable();
}

bool CombinedDroneAwarenessHandler::in_flight() const {
    return (*combined_drone_awareness_adapter_)->in_flight();
}

int CombinedDroneAwarenessHandler::on_cable_id() const {
    return (*combined_drone_awareness_adapter_)->on_cable_id();
}

std::string CombinedDroneAwarenessHandler::GroundEstimateDescription() const {
    std::lock_guard<std::mutex> lock(ground_estimator_mutex_);
    return ground_estimator_.Describe(std::chrono::steady_clock::now());
}

double CombinedDroneAwarenessHandler::ground_altitude_estimate() const {
    return (*combined_drone_awareness_adapter_)->ground_altitude_estimate();
}

drone_location_t CombinedDroneAwarenessHandler::drone_location(int &on_cable_id) const {
    on_cable_id = this->on_cable_id();
    return (*combined_drone_awareness_adapter_)->drone_location();
}

bool CombinedDroneAwarenessHandler::gripper_open() const {
    return (*combined_drone_awareness_adapter_)->gripper_open();
}

GripperEvidence CombinedDroneAwarenessHandler::gripper_evidence() const {
    std::lock_guard<std::mutex> lock(gripper_evidence_mutex_);
    return gripper_evidence_;
}

bool CombinedDroneAwarenessHandler::gripper_latched(std::chrono::steady_clock::time_point now) const {
    return gripper_evidence().Latched(now);
}

bool CombinedDroneAwarenessHandler::gripper_status_fresh(std::chrono::steady_clock::time_point now) const {
    return gripper_evidence().StatusFresh(now);
}

bool CombinedDroneAwarenessHandler::gripper_fresh_open(std::chrono::steady_clock::time_point now) const {
    return gripper_evidence().FreshOpen(now);
}

bool CombinedDroneAwarenessHandler::gripper_release_confirmed(std::chrono::steady_clock::time_point now) const {
    return gripper_evidence().ReleaseConfirmed(now);
}

bool CombinedDroneAwarenessHandler::gripper_commanded_close(std::chrono::steady_clock::time_point now) const {
    return gripper_evidence().CommandedClose(now);
}

std::string CombinedDroneAwarenessHandler::gripper_cable_landing_refusal(
    std::chrono::steady_clock::time_point now
) const {
    return gripper_evidence().CableLandingRefusal(now);
}

std::optional<CombinedDroneAwarenessHandler::Px4LandState> CombinedDroneAwarenessHandler::px4_land_state() const {
    return px4_land_state_.Load();
}

bool CombinedDroneAwarenessHandler::px4_airborne(std::chrono::steady_clock::time_point now) const {
    const auto state = px4_land_state_.Load();
    return state &&
        now - state->received_at <= kPx4LandStateMaxAge &&
        !state->landed && !state->maybe_landed && !state->ground_contact;
}

bool CombinedDroneAwarenessHandler::flying_on_own_thrust(std::chrono::steady_clock::time_point now) const {
    const auto setpoint = px4_thrust_setpoint(now);
    return px4_airborne(now) && setpoint && std::isfinite(setpoint->thrust_up) &&
        setpoint->thrust_up >= kMinOwnThrust;
}

std::optional<HoverThrustMeter::Estimate> CombinedDroneAwarenessHandler::measured_hover_thrust() const {
    std::lock_guard<std::mutex> lock(hover_thrust_meter_mutex_);
    return hover_thrust_meter_.estimate();
}

std::optional<HoverThrustMeter::Estimate> CombinedDroneAwarenessHandler::px4_free_flight_hover_thrust() const {
    std::lock_guard<std::mutex> lock(hover_thrust_meter_mutex_);
    return px4_free_flight_hover_;
}

std::optional<CombinedDroneAwarenessHandler::Px4ThrustSetpoint> CombinedDroneAwarenessHandler::px4_thrust_setpoint(
    std::chrono::steady_clock::time_point now
) const {
    const auto setpoint = px4_thrust_setpoint_.Load();
    if (!setpoint || now - setpoint->received_at > kPx4ThrustSetpointMaxAge ||
        !std::isfinite(setpoint->thrust_up)) {
        return std::nullopt;
    }
    return setpoint;
}

drone_location_t CombinedDroneAwarenessHandler::drone_location() const {
    return (*combined_drone_awareness_adapter_)->drone_location();
}

tf2_ros::Buffer::SharedPtr CombinedDroneAwarenessHandler::tf_buffer() const {
    return tf_buffer_;
}

void CombinedDroneAwarenessHandler::registerOffboardMode(int navigation_state_id) {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::RegisterOffboardMode(): Registering offboard mode with id %d", navigation_state_id);

    std::vector<int> offboard_states = offboard_nav_state_ids_.Load();

    if (std::find(offboard_states.begin(), offboard_states.end(), navigation_state_id) == offboard_states.end()) {
        offboard_states.push_back(navigation_state_id);
        offboard_nav_state_ids_.Store(offboard_states);
    }

}

void CombinedDroneAwarenessHandler::deregisterOffboardMode(int navigation_state_id) {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::DeregisterOffboardMode(): Deregistering offboard mode with id %d", navigation_state_id);

    std::vector<int> offboard_states = offboard_nav_state_ids_.Load();

    offboard_states.erase(std::remove(offboard_states.begin(), offboard_states.end(), navigation_state_id), offboard_states.end());

    offboard_nav_state_ids_.Store(offboard_states);

}

void CombinedDroneAwarenessHandler::updateCombinedDroneAwareness() {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::updateCombinedDroneAwareness(): Updating combined drone awareness");

    // Update the combined drone awareness
    std::lock_guard<std::mutex> awareness_lock(awareness_update_mutex_);
    CombinedDroneAwarenessAdapter adapter = *combined_drone_awareness_adapter_;

    updateCombinedDroneAwarenessFromVehicleStatus(adapter);
    updateCombinedDroneAwarenessFromVehicleOdometry(adapter);
    updateCombinedDroneAwarenessFromPowerline(adapter);
    updateCombinedDroneAwarenessFromTarget(adapter);
    updateCombinedDroneAwarenessFromGripperStatus(adapter);

    // Update the combined drone awareness
    *combined_drone_awareness_adapter_ = adapter;

}

void CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromVehicleStatus() {

    std::lock_guard<std::mutex> awareness_lock(awareness_update_mutex_);
    CombinedDroneAwarenessAdapter adapter = *combined_drone_awareness_adapter_;

    updateCombinedDroneAwarenessFromVehicleStatus(adapter);
    updateCombinedDroneAwarenessFromTarget(adapter);

    *combined_drone_awareness_adapter_ = adapter;

}

void CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromVehicleStatus(CombinedDroneAwarenessAdapter & adapter) {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromVehicleStatus(): Updating combined drone awareness from vehicle status");

    // Update the armed and offboard states
    if (vehicle_status_adapter_history_->empty()) {
        adapter.armed() = false;
        adapter.offboard() = false;
    } else {
        adapter.armed() = (*vehicle_status_adapter_history_)[0].arming_state() == iii_drone::adapters::px4::ARMING_STATE_ARMED;

        int navigation_state_id = (*vehicle_status_adapter_history_)[0].nav_state();

        std::vector<int> offboard_states = offboard_nav_state_ids_.Load();

        adapter.offboard() = (std::find(offboard_states.begin(), offboard_states.end(), navigation_state_id) != offboard_states.end());

    }

    // Update the drone location:
    updateDroneLocation(adapter);

}

void CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromVehicleOdometry() {

    std::lock_guard<std::mutex> awareness_lock(awareness_update_mutex_);
    CombinedDroneAwarenessAdapter adapter = *combined_drone_awareness_adapter_;

    updateCombinedDroneAwarenessFromVehicleOdometry(adapter);
    updateCombinedDroneAwarenessFromTarget(adapter);

    *combined_drone_awareness_adapter_ = adapter;

}

void CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromVehicleOdometry(CombinedDroneAwarenessAdapter & adapter) {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromVehicleOdometry(): Updating combined drone awareness from vehicle odometry");

    // Update the ground altitude estimate
    updateGroundAltitudeEstimate(adapter);

    adapter.ground_altitude_estimate() = ground_altitude_estimate_->Load();
    adapter.ground_altitude_estimate_amsl() = ground_altitude_estimate_amsl_->Load();

    // Update the drone location
    updateDroneLocation(adapter);

    // Update state
    adapter.state() = GetState();

}

void CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromPowerline() {

    std::lock_guard<std::mutex> awareness_lock(awareness_update_mutex_);
    CombinedDroneAwarenessAdapter adapter = *combined_drone_awareness_adapter_;

    updateCombinedDroneAwarenessFromPowerline(adapter);
    updateCombinedDroneAwarenessFromTarget(adapter);

    *combined_drone_awareness_adapter_ = adapter;

}

void CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromPowerline(CombinedDroneAwarenessAdapter & adapter) {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromPowerline(): Updating combined drone awareness from powerline");

    // Update the target cable position known
    if (powerline_adapter_history_->empty() || !adapter.has_target()) {
        return;
    } else if (adapter.target_adapter().target_type() == TARGET_TYPE_CABLE) {
        int target_cable_id = adapter.target_adapter().target_id();
        adapter.target_position_known() = (*powerline_adapter_history_)[0].HasLine(target_cable_id);
    }

    // Update the drone location
    updateDroneLocation(adapter);

}

void CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromGripperStatus() {

    std::lock_guard<std::mutex> awareness_lock(awareness_update_mutex_);
    CombinedDroneAwarenessAdapter adapter = *combined_drone_awareness_adapter_;

    updateCombinedDroneAwarenessFromTarget(adapter);
    updateCombinedDroneAwarenessFromGripperStatus(adapter);

    *combined_drone_awareness_adapter_ = adapter;

}

void CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromGripperStatus(CombinedDroneAwarenessAdapter & adapter) {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromGripperStatus(): Updating combined drone awareness from gripper status");

    // Update the gripper open flag
    if (gripper_status_adapter_history_->empty()) {
        adapter.gripper_open() = true;
    } else {
        adapter.gripper_open() = (*gripper_status_adapter_history_)[0].open();
    }

    // Latched only on a confirmed run of fresh CLOSED frames: one frame, an
    // OPEN frame or a silent board is not a latch.
    adapter.gripper_latched() = gripper_latched();

    updateDroneLocation(adapter);

}

void CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromTarget() {

    std::lock_guard<std::mutex> awareness_lock(awareness_update_mutex_);
    CombinedDroneAwarenessAdapter adapter = *combined_drone_awareness_adapter_;

    updateCombinedDroneAwarenessFromTarget(adapter);

    *combined_drone_awareness_adapter_ = adapter;

}

void CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromTarget(CombinedDroneAwarenessAdapter & adapter) {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::updateCombinedDroneAwarenessFromTarget(): Updating combined drone awareness from target");

    // Update the target cable id
    adapter.target_adapter() = target_adapter_->Load();

    // Update the target cable position known
    if (adapter.target_adapter().target_type() == TARGET_TYPE_CABLE) {
        if (powerline_adapter_history_->empty()) {
            adapter.target_position_known() = false;
        } else {
            int target_cable_id = adapter.target_adapter().target_id();
            adapter.target_position_known() = (*powerline_adapter_history_)[0].HasLine(target_cable_id);
        }
    } else {
        adapter.target_position_known() = false;
    }

}

void CombinedDroneAwarenessHandler::updateGroundAltitudeEstimate(
    const CombinedDroneAwarenessAdapter & adapter
) {

    // Every odometry update offers its sample; the estimator takes one per
    // ground_estimate_update_period_ms by the samples' own times. No gate on
    // the drone location: until 2026-12-13 a sample was offered only while
    // has_found_initial_location_ held, which a disarmed vehicle above the
    // landed threshold toggles on every location update (vehicle status and
    // odometry each run one), so a rest on a conductor or on higher terrain
    // was evaluated or not depending on how the callbacks interleaved.
    if (vehicle_odometry_adapter_history_->empty() || vehicle_status_adapter_history_->empty()) {
        return;
    }

    const auto odometry = (*vehicle_odometry_adapter_history_)[0];
    GroundAltitudeObservation observation;
    observation.now = std::chrono::steady_clock::now();
    observation.sample_time_ns = odometry.stamp().nanoseconds();
    observation.position = odometry.position();
    observation.armed = adapter.armed();
    observation.has_cable_target = adapter.has_target();
    observation.gripper_latched = adapter.gripper_latched();
    observation.on_cable = adapter.drone_location() == DRONE_LOCATION_ON_CABLE;

    GroundAltitudeEstimator::Config config;
    config.window_size = static_cast<std::size_t>(std::max<int64_t>(1,
        configuration_->GetParameter("/control/maneuver_controller/ground_estimate_window_size").as_int()));
    // Read at use: a change from the Configuration view applies to the next sample.
    config.max_rise_m = configuration_->GetParameter("/control/maneuver_controller/ground_estimate_max_rise_m").as_double();
    config.sample_period = std::chrono::milliseconds(
        configuration_->GetParameter("/control/maneuver_controller/ground_estimate_update_period_ms").as_int());

    if (observation.armed) {
        // Every armed update marks the flight, so the next rest is compared
        // with the estimate however briefly the vehicle was armed.
        std::lock_guard<std::mutex> lock(ground_estimator_mutex_);
        // iii-parameter-snapshot: /control/maneuver_controller/ground_estimate_max_rise_m read at every sample above; the estimator keeps only this sample's outcome
        ground_estimator_.Observe(observation, config);
        return;
    }

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::updateGroundAltitudeEstimate(): Updating ground altitude estimate");

    GroundAltitudeOutcome outcome;
    bool outcome_changed;
    double ground_altitude_estimate;
    std::string description;
    {
        std::lock_guard<std::mutex> lock(ground_estimator_mutex_);
        const double previous = ground_estimator_.estimate();
        outcome = ground_estimator_.Observe(observation, config);
        if (outcome == GroundAltitudeOutcome::Skipped) return;
        outcome_changed = ground_estimator_.outcome_changed();
        ground_altitude_estimate = ground_estimator_.estimate();
        if (outcome_changed) {
            description = ground_estimator_.Describe(observation.now);
            char prefix[160];
            std::snprintf(prefix, sizeof(prefix), "was %.3f m; ", previous);
            description = prefix + description;
        }
    }

    if (outcome_changed) {
        const point_t & p = observation.position;
        if (outcome == GroundAltitudeOutcome::Learned) {
            RCLCPP_INFO(  // log: edge ground estimate outcome (once per rest)
                node_->get_logger(),
                "Ground estimate: learning from the rest at world (%.2f, %.2f, %.2f) m (disarmed, off the cable, "
                "within %.2f m above the estimate or no flight since the last rest): %s",
                p.x(), p.y(), p.z(), config.max_rise_m, description.c_str());
        } else if (outcome == GroundAltitudeOutcome::HeldOnCable) {
            RCLCPP_INFO(  // log: edge ground estimate outcome (once per rest)
                node_->get_logger(),
                "Ground estimate: not learning the rest at world (%.2f, %.2f, %.2f) m: on the cable (cable target %s, "
                "gripper latched %s, on-cable location %s); %s",
                p.x(), p.y(), p.z(),
                observation.has_cable_target ? "set" : "none",
                observation.gripper_latched ? "yes" : "no",
                observation.on_cable ? "yes" : "no",
                description.c_str());
        } else if (outcome == GroundAltitudeOutcome::HeldElevated) {
            RCLCPP_WARN(  // log: edge ground estimate outcome (once per rest)
                node_->get_logger(),
                "Ground estimate: not learning the rest at world (%.2f, %.2f, %.2f) m: %.2f m above the estimate after "
                "a flight, more than ground_estimate_max_rise_m %.2f m (on a conductor, a pylon or a structure, not "
                "on the ground); minimum-altitude checks keep the old ground; %s",
                p.x(), p.y(), p.z(), p.z() - ground_altitude_estimate, config.max_rise_m, description.c_str());
        }
    }

    if (outcome != GroundAltitudeOutcome::Learned) {
        return;
    }

    ground_altitude_estimate_->Store(ground_altitude_estimate);

    // The local position's reference altitude is the AMSL altitude of the
    // local origin (PX4 computes the global altitude as ref_alt - z_NED), and
    // the odometry adapter's z points up, so ground AMSL = estimate + ref_alt.
    const double reference_altitude_amsl = local_reference_altitude_amsl_.load();
    ground_altitude_estimate_amsl_->Store(
        std::isfinite(reference_altitude_amsl)
            ? ground_altitude_estimate + reference_altitude_amsl
            : std::numeric_limits<double>::quiet_NaN());

    const auto now = std::chrono::steady_clock::now();
    if (std::isfinite(ground_tf_published_altitude_) &&
        std::abs(ground_altitude_estimate - ground_tf_published_altitude_) < 0.01 &&
        now - ground_tf_published_at_ < std::chrono::seconds(1)) {
        return;
    }
    ground_tf_published_altitude_ = ground_altitude_estimate;
    ground_tf_published_at_ = now;

    geometry_msgs::msg::TransformStamped ground_tf;

    ground_tf.header.stamp = node_->now();
    ground_tf.header.frame_id = configuration_->GetParameter("/tf/world_frame_id").as_string();
    ground_tf.child_frame_id = configuration_->GetParameter("/tf/ground_frame_id").as_string();

    ground_tf.transform = transformMsgFromTransform(
        vector_t(0, 0, ground_altitude_estimate),
        quaternion_t(1, 0, 0, 0)
    );

    tf_broadcaster_->sendTransform(ground_tf);

}

namespace {

const char * droneLocationName(int location) {
    switch (location) {
        case DRONE_LOCATION_ON_GROUND: return "on ground";
        case DRONE_LOCATION_IN_FLIGHT: return "in flight";
        case DRONE_LOCATION_ON_CABLE: return "on cable";
        default: return "unknown";
    }
}

}  // namespace

void CombinedDroneAwarenessHandler::logDroneLocationChange(const CombinedDroneAwarenessAdapter & adapter) {
    const int location = static_cast<int>(adapter.drone_location());
    const int on_cable_id = adapter.on_cable_id();
    std::lock_guard<std::mutex> lock(location_log_mutex_);
    if (location == logged_location_ && on_cable_id == logged_on_cable_id_) {
        return;
    }
    const auto now = std::chrono::steady_clock::now();
    if (logged_location_ >= 0 && now - last_location_log_ < std::chrono::seconds(1)) {
        ++suppressed_location_changes_;
        return;
    }
    const std::string suppressed = suppressed_location_changes_ > 0
        ? " after " + std::to_string(suppressed_location_changes_) + " change(s) within 1 s"
        : "";
    RCLCPP_INFO(  // log: edge logged_location_ (at most 1/s)
        node_->get_logger(),
        "drone location %s -> %s (on_cable_id %d)%s",
        droneLocationName(logged_location_),
        droneLocationName(location),
        on_cable_id,
        suppressed.c_str()
    );
    logged_location_ = location;
    logged_on_cable_id_ = on_cable_id;
    last_location_log_ = now;
    suppressed_location_changes_ = 0;
}

void CombinedDroneAwarenessHandler::updateDroneLocation(CombinedDroneAwarenessAdapter & adapter) {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::updateDroneLocation(): Updating drone location");

    // Logs a location change on every return below.
    struct LocationLog {
        CombinedDroneAwarenessHandler * handler;
        CombinedDroneAwarenessAdapter & adapter;
        ~LocationLog() { handler->logDroneLocationChange(adapter); }
    } location_log{this, adapter};

    if (vehicle_odometry_adapter_history_->empty() || vehicle_status_adapter_history_->empty()) {
        adapter.drone_location() = DRONE_LOCATION_UNKNOWN;
        adapter.on_cable_id() = -1;
        return;
    }

    const bool use_gripper_status_condition =
        configuration_->GetParameter("/control/maneuver_controller/use_gripper_status_condition").as_bool();
    // Only a confirmed latch puts the vehicle on the cable by the gripper
    // status; a single CLOSED frame, an old or a missing status does not.
    const bool gripper_closed =
        use_gripper_status_condition && adapter.gripper_latched();
    const auto mark_on_cable = [&adapter](int cable_id) {
        adapter.drone_location() = DRONE_LOCATION_ON_CABLE;
        adapter.on_cable_id() = cable_id;
    };
    const auto active_target_cable_id = [&adapter]() {
        if (
            adapter.has_target()
            && adapter.target_adapter().target_type() == TARGET_TYPE_CABLE
        ) {
            return adapter.target_adapter().target_id();
        }
        return -1;
    };

    iii_drone::adapters::px4::VehicleOdometryAdapter vehicle_odometry_adapter = (*vehicle_odometry_adapter_history_)[0];

    point_t drone_position = vehicle_odometry_adapter.position();

    // Check if on ground. Armed vehicles must remain flight-capable from the
    // maneuver layer even when operating close to the ground.
    if (
        !adapter.armed()
        && drone_position[2] - ground_altitude_estimate_->Load() < configuration_->GetParameter("/control/maneuver_controller/landed_altitude_threshold").as_double()
    ) {
        adapter.drone_location() = DRONE_LOCATION_ON_GROUND;
        adapter.on_cable_id() = -1;
        return;
    }

    if (gripper_closed) {
        mark_on_cable(active_target_cable_id());
        return;
    }

    // Check if on cable (a powerline without lines has nothing to be on, and
    // GetClosestLine would throw). History hands out copies: take one.
    std::optional<iii_drone::adapters::PowerlineAdapter> powerline;
    if (!powerline_adapter_history_->empty()) {
        powerline = (*powerline_adapter_history_)[0];
    }
    // Frozen lines are held relative to the drone: they put it on the cable
    // only with a confirmed latch (the raw evidence, whatever
    // use_gripper_status_condition says), never on their own.
    const uint8_t powerline_estimate = powerline_estimate_.load();
    const bool lines_count = iii_drone::perception::LineDistanceCountsForOnCable(
        powerline_estimate, adapter.gripper_latched());
    if (powerline && !powerline->single_line_adapters().empty() && !lines_count &&
        powerline_estimate == iii_drone_interfaces::msg::Powerline::ESTIMATE_FROZEN &&
        !frozen_lines_ignored_.exchange(true)) {
        RCLCPP_INFO(  // log: edge frozen_lines_ignored_
            node_->get_logger(),
            "CombinedDroneAwarenessHandler: the PL mapper's lines are frozen and no latch is confirmed; "
            "they do not place the vehicle on the cable");
    } else if (lines_count && frozen_lines_ignored_.exchange(false)) {
        RCLCPP_INFO(  // log: edge frozen_lines_ignored_
            node_->get_logger(),
            "CombinedDroneAwarenessHandler: the PL mapper's lines count for the on-cable check again");
    }
    if (powerline && !powerline->single_line_adapters().empty() && lines_count) {

        bool could_transform = false;

        geometry_msgs::msg::TransformStamped transform_stamped;
        try{
            transform_stamped = tf_buffer_->lookupTransform(
                configuration_->GetParameter("/tf/drone_frame_id").as_string(),
                configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string(),
                tf2::TimePointZero
            );

            could_transform = true;
            if (gripper_tf_missing_.exchange(false)) {
                RCLCPP_INFO(  // log: edge gripper_tf_missing_
                    node_->get_logger(),
                    "CombinedDroneAwarenessHandler: gripper transform available again");
            }

        } catch (tf2::TransformException & e) {
            if (!gripper_tf_missing_.exchange(true)) {
                RCLCPP_WARN(  // log: edge gripper_tf_missing_
                    node_->get_logger(),
                    "CombinedDroneAwarenessHandler: no transform %s -> %s: %s; the on-cable check is skipped until it returns",
                    configuration_->GetParameter("/tf/drone_frame_id").as_string().c_str(),
                    configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string().c_str(),
                    e.what());
            }
            could_transform = false;
        }

        if(could_transform) {

            vector_t v_drone_to_gripper = vectorFromTransformMsg(transform_stamped.transform);

            point_t gripper_position = drone_position + v_drone_to_gripper;

            const iii_drone::adapters::PowerlineAdapter & powerline_adapter = *powerline;

            iii_drone::adapters::SingleLineAdapter closest_line;

            bool found_closest_line = false;

            try {
                closest_line = powerline_adapter.GetClosestLine(gripper_position);
                found_closest_line = true;
            } catch (std::exception & e) {
                // Matters only when the location then falls back.
                RCLCPP_DEBUG_THROTTLE(
                    node_->get_logger(), *node_->get_clock(), 5000,
                    "CombinedDroneAwarenessHandler: no closest line: %s", e.what());
                found_closest_line = false;
            }

            if (found_closest_line) {

                point_t closest_line_position = closest_line.position();

                geometry_msgs::msg::PointStamped closest_line_position_stamped;
                closest_line_position_stamped.header.frame_id = closest_line.frame_id();
                closest_line_position_stamped.point = pointMsgFromPoint(closest_line_position);

                could_transform = false;

                try {
                    closest_line_position_stamped = tf_buffer_->transform(
                        closest_line_position_stamped,
                        configuration_->GetParameter("/tf/drone_frame_id").as_string()
                    );
                    could_transform = true;
                    if (closest_line_tf_missing_.exchange(false)) {
                        RCLCPP_INFO(  // log: edge closest_line_tf_missing_
                            node_->get_logger(),
                            "CombinedDroneAwarenessHandler: closest-line transform available again");
                    }
                } catch (tf2::TransformException & e) {
                    if (!closest_line_tf_missing_.exchange(true)) {
                        RCLCPP_WARN(  // log: edge closest_line_tf_missing_
                            node_->get_logger(),
                            "CombinedDroneAwarenessHandler: no transform %s -> %s for the closest line: %s; "
                            "the on-cable check is skipped until it returns",
                            closest_line_position_stamped.header.frame_id.c_str(),
                            configuration_->GetParameter("/tf/drone_frame_id").as_string().c_str(),
                            e.what());
                    }
                    could_transform = false;
                }

                if (could_transform) {

                    closest_line_position = pointFromPointMsg(closest_line_position_stamped.point);

                    float closest_line_distance = (closest_line_position - v_drone_to_gripper).norm();

                    if (closest_line_distance <= configuration_->GetParameter("/control/maneuver_controller/on_cable_max_euc_distance").as_double()) {
                        
                        mark_on_cable(closest_line.id());

                        return;

                    }
                }
            }
        }
    }

    // Check if in flight:
    if (adapter.armed()) {
        adapter.drone_location() = DRONE_LOCATION_IN_FLIGHT;
        return;

    }

    // Disarmed, off the cable and above the landed threshold over the ground
    // estimate (resting on a conductor without a latch, on a structure, on
    // higher terrain): on the ground. Until 2026-12-13 this branch also
    // flipped a has_found_initial_location_ flag on every status and
    // odometry update, which starved the ground estimator's sampling of such
    // a rest; the estimator no longer reads it and the flag is gone.
    adapter.drone_location() = DRONE_LOCATION_ON_GROUND;
    adapter.on_cable_id() = -1;

}

void CombinedDroneAwarenessHandler::publishMembers() {

    if(debug_) RCLCPP_DEBUG(node_->get_logger(), "CombinedDroneAwarenessHandler::publishMembers(): Publishing members");

    iii_drone::adapters::TargetAdapter target_adapter = target_adapter_->Load();

    if (target_adapter.target_type() != iii_drone::adapters::TARGET_TYPE_CABLE) {
        return;
    }

    iii_drone_interfaces::msg::Target target_msg = target_adapter.ToMsg();

    if (target_pub_->is_activated()) target_pub_->publish(target_msg);

    try {
        pose_t target_pose = GetPoseOfTarget(target_adapter);

        geometry_msgs::msg::PoseStamped target_pose_stamped;
        target_pose_stamped.header.stamp = node_->now();
        target_pose_stamped.header.frame_id = configuration_->GetParameter("/tf/world_frame_id").as_string();
        target_pose_stamped.pose = poseMsgFromPose(target_pose);

        if (target_pose_pub_->is_activated()) target_pose_pub_->publish(target_pose_stamped);
        if (target_pose_unavailable_.exchange(false)) {
            RCLCPP_INFO(  // log: edge target_pose_unavailable_
                node_->get_logger(), "CombinedDroneAwarenessHandler: pose of target cable %d available again",
                target_adapter.target_id());
        }

    } catch (std::runtime_error & e) {
        if (!target_pose_unavailable_.exchange(true)) {
            RCLCPP_INFO(  // log: edge target_pose_unavailable_
                node_->get_logger(), "CombinedDroneAwarenessHandler: pose of target cable %d unavailable: %s",
                target_adapter.target_id(), e.what());
        }
        RCLCPP_DEBUG_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 5000,
            "CombinedDroneAwarenessHandler: target pose not published: %s", e.what());
    }

    try {
        transform_matrix_t target_world_to_drone = ComputeTargetTransform(target_adapter);

        pose_t target_pose_world_to_drone = poseFromTransformMatrix(target_world_to_drone);

        geometry_msgs::msg::PoseStamped target_pose_world_to_drone_stamped;
        target_pose_world_to_drone_stamped.header.stamp = node_->now();
        target_pose_world_to_drone_stamped.header.frame_id = configuration_->GetParameter("/tf/world_frame_id").as_string();
        target_pose_world_to_drone_stamped.pose = poseMsgFromPose(target_pose_world_to_drone);

        if (target_drone_pose_pub_->is_activated()) target_drone_pose_pub_->publish(target_pose_world_to_drone_stamped);

    } catch (std::runtime_error & e) {
        RCLCPP_DEBUG_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 5000,
            "CombinedDroneAwarenessHandler: target drone pose not published: %s", e.what());
    }

}
