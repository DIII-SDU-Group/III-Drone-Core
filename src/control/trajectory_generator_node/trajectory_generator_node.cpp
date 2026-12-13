/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_core/control/trajectory_generator_node/trajectory_generator_node.hpp>
#include <iii_drone_core/control/maneuver/goal_rejection_reason.hpp>
#include <iii_drone_core/control/trajectory_generator_node/trajectory_interpolator_configuration.hpp>

#include <chrono>
#include <future>
#include <optional>
#include <iii_drone_core/utils/multi_threaded_executor.hpp>
#include <iii_drone_core/utils/transition_watch.hpp>

using namespace iii_drone::control::trajectory_generator_node;

namespace {

using LifecycleConfigurator = iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>;
using ParameterType = rclcpp::ParameterType;
using ConfigurationEntry = iii_drone::configuration::configuration_entry_t;

void DeclareManagedParameters(LifecycleConfigurator & configurator)
{
    const auto int_t = ParameterType::PARAMETER_INTEGER;
    const auto double_t = ParameterType::PARAMETER_DOUBLE;
    const auto string_t = ParameterType::PARAMETER_STRING;

    configurator.DeclareParameter("/control/dt", double_t);
    configurator.DeclareParameter("/control/trajectory_generator/cable_aware_grid_resolution_m", double_t);
    configurator.DeclareParameter("/control/trajectory_generator/cable_aware_grid_margin_m", double_t);
    configurator.DeclareParameter("/control/trajectory_generator/cable_aware_clearance_m", double_t);
    configurator.DeclareParameter("/control/trajectory_generator/cable_aware_max_astar_expansions", int_t);
    configurator.DeclareParameter("/control/trajectory_generator/cable_aware_planning_time_limit_s", double_t);
    configurator.DeclareParameter("/tf/world_frame_id", string_t);

    iii_drone::control::trajectory_generator_node::detail::ConfigureTrajectoryInterpolator(
        configurator
    );

    configurator.CreateConfiguration("cable_aware_trajectory_planner", {
        ConfigurationEntry("/control/trajectory_generator/cable_aware_grid_resolution_m", double_t),
        ConfigurationEntry("/control/trajectory_generator/cable_aware_grid_margin_m", double_t),
        ConfigurationEntry("/control/trajectory_generator/cable_aware_clearance_m", double_t),
        ConfigurationEntry("/control/trajectory_generator/cable_aware_max_astar_expansions", int_t),
        ConfigurationEntry("/control/trajectory_generator/cable_aware_planning_time_limit_s", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_avg_velocity_m_s", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_avg_yaw_rate_rad_s", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_velocity_m_s", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_up_velocity_m_s", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_down_velocity_m_s", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_acceleration_m_s2", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_yaw_rate_rad_s", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_yaw_acceleration_rad_s2", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/reference_trajectory_length_N", int_t),
        ConfigurationEntry("/control/dt", double_t),
    });
}

}  // namespace

/*****************************************************************************/
// Implementation
/*****************************************************************************/

TrajectoryGeneratorNode::TrajectoryGeneratorNode(
    const std::string node_name,
    const std::string node_namespace,
    const rclcpp::NodeOptions & options
) : LifecycleNode(node_name, node_namespace, options) {
    auto set_logger_level = [this](int severity) {
        const rcutils_ret_t ret = rcutils_logging_set_logger_level(this->get_logger().get_name(), severity);
        if (ret != RCUTILS_RET_OK) {
            RCLCPP_WARN(this->get_logger(), "Failed to set logger level, rcutils_ret_t=%d", static_cast<int>(ret));
        }
    };

	const char * log_level_env = std::getenv("TRAJECTORY_GENERATOR_LOG_LEVEL");
	std::string log_level = log_level_env == nullptr ? "" : log_level_env;

	if (log_level != "") {

		// Convert to upper case:
		std::transform(
			log_level.begin(), 
			log_level.end(), 
			log_level.begin(), 
			[](unsigned char c){ return std::toupper(c); }
		);

		if (log_level == "DEBUG") {
			set_logger_level(RCUTILS_LOG_SEVERITY_DEBUG);
		} else if (log_level == "INFO") {
			set_logger_level(RCUTILS_LOG_SEVERITY_INFO);
		} else if (log_level == "WARN") {
			set_logger_level(RCUTILS_LOG_SEVERITY_WARN);
		} else if (log_level == "ERROR") {
			set_logger_level(RCUTILS_LOG_SEVERITY_ERROR);
		} else if (log_level == "FATAL") {
			set_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
		}

	}

    trajectory_path_publisher_ = this->create_publisher<nav_msgs::msg::Path>(
        "trajectory_path",
        10
    );

    target_pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "target_pose",
        10
    );

    trajectory_compute_time_publisher_ = this->create_publisher<iii_drone_interfaces::msg::TrajectoryComputeTime>(
        "trajectory_compute_time",
        10
    );

    RCLCPP_INFO(this->get_logger(), "TrajectoryGeneratorNode::TrajectoryGeneratorNode(): Ready.");

}

TrajectoryGeneratorNode::~TrajectoryGeneratorNode() {

    RCLCPP_INFO(this->get_logger(), "TrajectoryGeneratorNode::~TrajectoryGeneratorNode(): Terminating.");

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn TrajectoryGeneratorNode::on_configure(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(this->get_logger(), "TrajectoryGeneratorNode::on_configure(): Configuring.");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_configure(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "TrajectoryGeneratorNode::on_configure(): Failed to configure parent class."
        );
        return parent_return;
    }

    RCLCPP_DEBUG(
        this->get_logger(), 
        "TrajectoryGeneratorNode::on_configure(): Initializing configurator."
    );

    configurator_ = std::make_shared<iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>>(
        this,
        "trajectory_generator"
    );
    DeclareManagedParameters(*configurator_);
    configurator_->validate();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn TrajectoryGeneratorNode::on_cleanup(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(this->get_logger(), "TrajectoryGeneratorNode::on_cleanup(): Cleaning up.");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_cleanup(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "TrajectoryGeneratorNode::on_cleanup(): Failed to cleanup parent class."
        );
        return parent_return;
    }

    RCLCPP_DEBUG(
        this->get_logger(), 
        "TrajectoryGeneratorNode::on_cleanup(): Cleaning up configurator."
    );

    configurator_.reset();
    configurator_ = nullptr;

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn TrajectoryGeneratorNode::on_activate(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(this->get_logger(), "TrajectoryGeneratorNode::on_activate(): Activating.");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_activate(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "TrajectoryGeneratorNode::on_activate(): Failed to activate parent class."
        );
        return parent_return;
    }

    iii_drone::utils::TransitionWatch watch(get_logger(), "TrajectoryGeneratorNode::on_activate()");
    watch.Step("creating the trajectory interpolator and the cable-aware planner");
    auto trajectory_interpolator = std::make_shared<TrajectoryInterpolator> (
        configurator_->GetConfiguration("trajectory_interpolator"),
        this
    );

    auto cable_aware_trajectory_planner = std::make_shared<CableAwareTrajectoryPlanner> (
        configurator_->GetConfiguration("cable_aware_trajectory_planner"),
        this
    );
    {
        std::lock_guard<std::mutex> lock(active_members_mutex_);
        trajectory_interpolator_ = std::move(trajectory_interpolator);
        cable_aware_trajectory_planner_ = std::move(cable_aware_trajectory_planner);
    }
    watch.Step("creating the overview client and the compute service");

    powerline_overview_client_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::Reentrant
    );
    {
        auto client = this->create_client<iii_drone_interfaces::srv::GetPowerlineOverview>(
            "/mission/powerline_overview_provider/get_powerline_overview",
            rclcpp::ServicesQoS(),
            powerline_overview_client_cb_group_
        );
        std::lock_guard<std::mutex> lock(active_members_mutex_);
        get_powerline_overview_client_ = std::move(client);
    }

    compute_reference_trajectory_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::Reentrant
    );
    compute_reference_trajectory_service_ = this->create_service<iii_drone_interfaces::srv::ComputeReferenceTrajectory>(
        "compute_reference_trajectory",
        std::bind(
            &TrajectoryGeneratorNode::computeReferenceTrajectoryCallback, 
            this, 
            std::placeholders::_1, 
            std::placeholders::_2
        ),
        rclcpp::ServicesQoS(),
        compute_reference_trajectory_cb_group_
    );

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn TrajectoryGeneratorNode::on_deactivate(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(this->get_logger(), "TrajectoryGeneratorNode::on_deactivate(): Deactivating.");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_deactivate(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "TrajectoryGeneratorNode::on_deactivate(): Failed to deactivate parent class."
        );
        return parent_return;
    }

    iii_drone::utils::TransitionWatch watch(get_logger(), "TrajectoryGeneratorNode::on_deactivate()");
    watch.Step("removing the compute service");
    compute_reference_trajectory_service_->clear_on_new_request_callback();
    compute_reference_trajectory_service_.reset();
    compute_reference_trajectory_service_ = nullptr;

    // A request still running keeps its own copies; the last one destroys
    // the planners when it returns.
    watch.Step("releasing the planners and the overview client");
    TrajectoryInterpolator::SharedPtr trajectory_interpolator;
    CableAwareTrajectoryPlanner::SharedPtr cable_aware_trajectory_planner;
    rclcpp::Client<iii_drone_interfaces::srv::GetPowerlineOverview>::SharedPtr overview_client;
    {
        std::lock_guard<std::mutex> lock(active_members_mutex_);
        trajectory_interpolator = std::move(trajectory_interpolator_);
        cable_aware_trajectory_planner = std::move(cable_aware_trajectory_planner_);
        overview_client = std::move(get_powerline_overview_client_);
        trajectory_interpolator_ = nullptr;
        cable_aware_trajectory_planner_ = nullptr;
        get_powerline_overview_client_ = nullptr;
    }

    powerline_overview_client_cb_group_.reset();
    powerline_overview_client_cb_group_ = nullptr;

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn TrajectoryGeneratorNode::on_shutdown(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(this->get_logger(), "TrajectoryGeneratorNode::on_shutdown(): Shutting down.");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_shutdown(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "TrajectoryGeneratorNode::on_shutdown(): Failed to shutdown parent class."
        );
        return parent_return;
    }

    // Create and start thread detached which sleeps for 1 second, then shuts down rclcpp
    std::thread shutdown_thread([this](){
        std::this_thread::sleep_for(std::chrono::seconds(1));
        rclcpp::shutdown();
    });
    shutdown_thread.detach();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn TrajectoryGeneratorNode::on_error(const rclcpp_lifecycle::State & state) {

    // ERROR, not FATAL: the process lives on (FATAL is for a process end).
    RCLCPP_ERROR(
        this->get_logger(),
        "TrajectoryGeneratorNode: lifecycle error from state %s; see the preceding error",
        state.label().c_str());

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_error(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "TrajectoryGeneratorNode::on_error(): Failed to error parent class."
        );
        return parent_return;
    }

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

// log: per-request (one trajectory request)
void TrajectoryGeneratorNode::computeReferenceTrajectoryCallback(
    const std::shared_ptr<iii_drone_interfaces::srv::ComputeReferenceTrajectory::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::ComputeReferenceTrajectory::Response> response
) {

    adapters::StateAdapter state_adapter(request->state);
    adapters::ReferenceAdapter reference_adapter(request->reference);
    adapters::ReferenceAdapter start_reference_adapter(request->start_reference);

    // Compute the reference trajectory
    ReferenceTrajectory ref_traj;

    // Measure time
    uint64_t nanoseconds;
    std::string type;
    
    // The planners outlive a deactivation that runs while this request does.
    CableAwareTrajectoryPlanner::SharedPtr cable_aware_planner;
    TrajectoryInterpolator::SharedPtr trajectory_interpolator;
    rclcpp::Client<iii_drone_interfaces::srv::GetPowerlineOverview>::SharedPtr overview_client;
    {
        std::lock_guard<std::mutex> lock(active_members_mutex_);
        cable_aware_planner = cable_aware_trajectory_planner_;
        trajectory_interpolator = trajectory_interpolator_;
        overview_client = get_powerline_overview_client_;
    }
    std::string plan_summary;
    try {
    if (!cable_aware_planner || !trajectory_interpolator) {
        throw std::runtime_error("TrajectoryGeneratorNode: the trajectory generator is not active.");
    }
    if ((trajectory_mode_t)request->trajectory_mode.mode == trajectory_mode_t::cable_aware) {
        type = "CableAwareAStarLLS";
        RCLCPP_DEBUG(
            this->get_logger(),
            "TrajectoryGeneratorNode::computeReferenceTrajectoryCallback(): Using cable-aware A* + LLS smoothing."
        );
        std::lock_guard<std::mutex> planner_lock(cable_aware_planner_mutex_);
        auto start = std::chrono::high_resolution_clock::now();
        const std::optional<double> altitude_floor_m = request->has_altitude_floor
            ? std::optional<double>(request->altitude_floor_m) : std::nullopt;
        // Only a new plan needs the stored overview; a request that samples
        // the active trajectory (20 Hz while the maneuver streams) does not
        // fetch it again.
        const bool plans = cable_aware_planner->NeedsPlan(reference_adapter.reference(), request->reset);
        try {
            const iii_drone::adapters::PowerlineAdapter powerline = plans
                ? getStoredPowerlineOverview(overview_client) : iii_drone::adapters::PowerlineAdapter();
            ref_traj = cable_aware_planner->ComputeReferenceTrajectory(
                state_adapter.state(),
                reference_adapter.reference(),
                powerline,
                request->reset,
                altitude_floor_m
            );
        } catch (...) {
            if (plans && cable_aware_planner->LastPlanSummary().planned) {
                plan_summary = cable_aware_planner->LastPlanSummary().Describe();
            }
            throw;
        }
        if (plans) plan_summary = cable_aware_planner->LastPlanSummary().Describe();
        auto end = std::chrono::high_resolution_clock::now();
        nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count();
    } else {
        type = "Interpolation";
        RCLCPP_DEBUG(
            this->get_logger(), 
            "TrajectoryGeneratorNode::computeReferenceTrajectoryCallback(): Using interpolation."
        );
        std::lock_guard<std::mutex> interpolator_lock(trajectory_interpolator_mutex_);
        auto start = std::chrono::high_resolution_clock::now();
        if (static_cast<trajectory_mode_t>(request->trajectory_mode.mode) ==
            trajectory_mode_t::bounded_positional) {
            const Reference start = request->use_start_reference
                ? start_reference_adapter.reference()
                : Reference(state_adapter.state().position(), state_adapter.state().yaw());
            ref_traj = trajectory_interpolator->ComputeBoundedPositionalTrajectory(
                start, reference_adapter.reference(), request->set_reference, request->reset);
        } else if (request->use_start_reference) {
            RCLCPP_DEBUG(
                this->get_logger(),
                "TrajectoryGeneratorNode::computeReferenceTrajectoryCallback(): Using full start reference for interpolation."
            );
            ref_traj = trajectory_interpolator->ComputeReferenceTrajectory(
                start_reference_adapter.reference(),
                reference_adapter.reference(),
                request->set_reference,
                request->reset,
                static_cast<trajectory_mode_t>(request->trajectory_mode.mode) == trajectory_mode_t::cable_takeoff
            );
        } else {
            ref_traj = trajectory_interpolator->ComputeReferenceTrajectory(
                state_adapter.state(),
                reference_adapter.reference(),
                request->set_reference,
                request->reset
            );
        }
        auto end = std::chrono::high_resolution_clock::now();
        nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count();
    }
    } catch (const std::exception & ex) {
        const auto * coded = dynamic_cast<const iii_drone::control::maneuver::CodedFailure *>(&ex);
        response->reason_code = coded ? coded->code() : iii_drone::control::maneuver::ReasonCode::PLANNER_FAILED;
        RCLCPP_ERROR(
            this->get_logger(),
            "TrajectoryGeneratorNode::computeReferenceTrajectoryCallback(): Trajectory computation failed [reason_code=%s]: %s",
            response->reason_code.c_str(),
            ex.what()
        );
        ref_traj = ReferenceTrajectory({Reference(state_adapter.state())});
        nanoseconds = 0;
        type = "FailedFallback";
        response->success = false;
        response->error_message = ex.what();
    }

    if (type != "FailedFallback") {
        response->success = true;
        response->error_message = "";
        response->reason_code = "";
    }
    response->plan_summary = plan_summary;

    // HIL: a FlyToPosition interpolation request went unanswered for ~4.7 s
    // (the maneuver controller reused its last trajectory). Report slow
    // computations so a recurrence shows whether the time is spent here.
    constexpr uint64_t kSlowComputationNs = 500000000ULL;
    if (nanoseconds > kSlowComputationNs) {
        RCLCPP_WARN(
            this->get_logger(),
            "TrajectoryGeneratorNode::computeReferenceTrajectoryCallback(): %s trajectory computation took %.0f ms (trajectory mode %d, reset %d)%s%s",
            type.c_str(),
            static_cast<double>(nanoseconds) * 1.0e-6,
            static_cast<int>(request->trajectory_mode.mode),
            static_cast<int>(request->reset),
            plan_summary.empty() ? "" : "; ",
            plan_summary.c_str()
        );
    }

    // Set the response
    adapters::ReferenceTrajectoryAdapter ref_traj_adapter(ref_traj);
    iii_drone_interfaces::msg::ReferenceTrajectory msg = ref_traj_adapter.ToMsg();

    response->reference_trajectory = msg;

    publishTrajectoryPath(ref_traj_adapter);
    publishTargetPose(reference_adapter);

    iii_drone_interfaces::msg::TrajectoryComputeTime compute_time_msg;
    compute_time_msg.nanoseconds = nanoseconds;
    compute_time_msg.trajectory_type = type;

    if (trajectory_compute_time_publisher_->is_activated()) trajectory_compute_time_publisher_->publish(compute_time_msg);

}

void TrajectoryGeneratorNode::publishTrajectoryPath(const adapters::ReferenceTrajectoryAdapter & reference_trajectory_adapter) {

    nav_msgs::msg::Path path_msg = reference_trajectory_adapter.ToPathMsg(configurator_->GetParameter("/tf/world_frame_id").as_string());

    if (trajectory_path_publisher_->is_activated()) trajectory_path_publisher_->publish(path_msg);

}

void TrajectoryGeneratorNode::publishTargetPose(const adapters::ReferenceAdapter & reference_adapter) {

    geometry_msgs::msg::PoseStamped pose_msg = reference_adapter.ToPoseStampedMsg(configurator_->GetParameter("/tf/world_frame_id").as_string());
    if (target_pose_publisher_->is_activated()) target_pose_publisher_->publish(pose_msg);

}

iii_drone::adapters::PowerlineAdapter TrajectoryGeneratorNode::getStoredPowerlineOverview(
    const rclcpp::Client<iii_drone_interfaces::srv::GetPowerlineOverview>::SharedPtr & client
) {

    if (!client) {
        throw std::runtime_error("TrajectoryGeneratorNode: powerline overview client is not initialized.");
    }

    if (!client->wait_for_service(std::chrono::milliseconds(500))) {
        throw std::runtime_error(
            "TrajectoryGeneratorNode: cable-aware trajectory requested, but stored powerline overview service is unavailable."
        );
    }

    auto request = std::make_shared<iii_drone_interfaces::srv::GetPowerlineOverview::Request>();
    auto future = client->async_send_request(request);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);

    while (rclcpp::ok() && future.wait_for(std::chrono::milliseconds(20)) != std::future_status::ready) {
        if (std::chrono::steady_clock::now() >= deadline) {
            throw std::runtime_error(
                "TrajectoryGeneratorNode: timed out waiting for stored powerline overview."
            );
        }
    }

    if (future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        throw std::runtime_error("TrajectoryGeneratorNode: stored powerline overview request did not complete.");
    }

    auto response = future.get();
    if (!response->success) {
        throw std::runtime_error(
            "TrajectoryGeneratorNode: cable-aware trajectory rejected because no stored powerline overview is available."
        );
    }

    if (response->stored_powerline.lines.empty()) {
        throw std::runtime_error(
            "TrajectoryGeneratorNode: cable-aware trajectory rejected because stored powerline overview has no lines."
        );
    }

    RCLCPP_DEBUG(
        this->get_logger(),
        "TrajectoryGeneratorNode::getStoredPowerlineOverview(): Using stored powerline overview with %zu line(s).",
        response->stored_powerline.lines.size()
    );

    return iii_drone::adapters::PowerlineAdapter(response->stored_powerline);

}

int main(int argc, char * argv[]) {

    setvbuf(stdout, NULL, _IONBF, BUFSIZ);
    rclcpp::init(argc, argv);

    iii_drone::utils::MultiThreadedExecutor executor;

    auto node = std::make_shared<TrajectoryGeneratorNode>();

    executor.add_node(node->get_node_base_interface());

    try {
        
        executor.spin();

    } catch(const std::exception& e) {
        RCLCPP_FATAL(node->get_logger(), "TrajectoryGeneratorNode main loop failed: %s", e.what());
        node.reset();

    }
    
	if (rclcpp::ok()) {
		node.reset();
		rclcpp::shutdown();
	}

    return 0;

}
