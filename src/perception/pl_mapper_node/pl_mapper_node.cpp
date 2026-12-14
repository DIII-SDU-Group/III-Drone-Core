/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <algorithm>
#include "iii_drone_core/perception/pl_mapper_node/pl_mapper_node.hpp"
#include <iii_drone_core/utils/multi_threaded_executor.hpp>

using namespace iii_drone::perception::pl_mapper_node;
using namespace iii_drone::math;
using namespace iii_drone::types;

namespace {

using LifecycleConfigurator = iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>;
using ParameterType = rclcpp::ParameterType;
using ConfigurationEntry = iii_drone::configuration::configuration_entry_t;

// Upper bound for on_activate() to wait for the static drone->mmWave transform
// (published by the tf entity) before failing the activation transition.
// Kept well below the supervisor's 30 s change_state timeout.
constexpr std::chrono::seconds kMmwaveTransformWaitTimeout{10};

// Running lines count as measured while a radar scan was fused this recently
// (the radar publishes at 30 Hz); older, they are only predicted.
constexpr std::chrono::nanoseconds kMeasurementFreshFor{std::chrono::seconds(1)};

void DeclareManagedParameters(LifecycleConfigurator & configurator)
{
    const auto bool_t = ParameterType::PARAMETER_BOOL;
    const auto int_t = ParameterType::PARAMETER_INTEGER;
    const auto double_t = ParameterType::PARAMETER_DOUBLE;
    const auto string_t = ParameterType::PARAMETER_STRING;

    configurator.DeclareParameter("/perception/begin_running", bool_t);
    configurator.DeclareParameter("/perception/pl_mapper/kf_r", double_t);
    configurator.DeclareParameter("/perception/pl_mapper/kf_q", double_t);
    configurator.DeclareParameter("/perception/pl_mapper/alive_cnt_low_thresh", int_t);
    configurator.DeclareParameter("/perception/pl_mapper/alive_cnt_high_thresh", int_t);
    configurator.DeclareParameter("/perception/pl_mapper/alive_cnt_ceiling", int_t);
    configurator.DeclareParameter("/perception/pl_mapper/min_point_dist", double_t);
    configurator.DeclareParameter("/perception/pl_mapper/max_point_dist", double_t);
    configurator.DeclareParameter("/perception/pl_mapper/view_cone_slope", double_t);
    configurator.DeclareParameter("/perception/pl_mapper/strict_min_point_dist", double_t);
    configurator.DeclareParameter("/perception/pl_mapper/strict_max_point_dist", double_t);
    configurator.DeclareParameter("/perception/pl_mapper/strict_view_cone_slope", double_t);
    configurator.DeclareParameter("/perception/pl_mapper/matching_line_max_dist", double_t);
    configurator.DeclareParameter("/perception/pl_mapper/point_cluster_radius", double_t);
    configurator.DeclareParameter("/perception/pl_mapper/new_line_exclusion_radius", double_t);
    configurator.DeclareParameter("/perception/pl_mapper/body_exclusion_boxes", ParameterType::PARAMETER_DOUBLE_ARRAY);
    configurator.DeclareParameter("/perception/pl_mapper/predict_callback_period_ms", int_t);
    configurator.DeclareParameter("/perception/pl_mapper/max_lines", int_t);
    configurator.DeclareParameter("/perception/pl_mapper/use_inter_line_positions", bool_t);
    configurator.DeclareParameter("/perception/pl_mapper/inter_pos_window_size", int_t);
    configurator.DeclareParameter("/perception/pl_mapper/overwrite_non_FOV_line_positions_from_inter_pos", bool_t);
    configurator.DeclareParameter("/tf/drone_frame_id", string_t);
    configurator.DeclareParameter("/tf/world_frame_id", string_t);
    configurator.DeclareParameter("/tf/cable_gripper_frame_id", string_t);
    configurator.DeclareParameter("/tf/mmwave_frame_id", string_t);

    configurator.CreateConfiguration("powerline", {
        ConfigurationEntry("/perception/pl_mapper/kf_r", double_t),
        ConfigurationEntry("/perception/pl_mapper/kf_q", double_t),
        ConfigurationEntry("/perception/pl_mapper/alive_cnt_low_thresh", int_t),
        ConfigurationEntry("/perception/pl_mapper/alive_cnt_high_thresh", int_t),
        ConfigurationEntry("/perception/pl_mapper/alive_cnt_ceiling", int_t),
        ConfigurationEntry("/perception/pl_mapper/matching_line_max_dist", double_t),
        ConfigurationEntry("/perception/pl_mapper/point_cluster_radius", double_t),
        ConfigurationEntry("/perception/pl_mapper/new_line_exclusion_radius", double_t),
        ConfigurationEntry("/perception/pl_mapper/max_lines", int_t),
        ConfigurationEntry("/perception/pl_mapper/min_point_dist", double_t),
        ConfigurationEntry("/perception/pl_mapper/max_point_dist", double_t),
        ConfigurationEntry("/perception/pl_mapper/view_cone_slope", double_t),
        ConfigurationEntry("/perception/pl_mapper/strict_min_point_dist", double_t),
        ConfigurationEntry("/perception/pl_mapper/strict_max_point_dist", double_t),
        ConfigurationEntry("/perception/pl_mapper/strict_view_cone_slope", double_t),
        ConfigurationEntry("/perception/pl_mapper/inter_pos_window_size", int_t),
        ConfigurationEntry("/perception/pl_mapper/overwrite_non_FOV_line_positions_from_inter_pos", bool_t),
        ConfigurationEntry("/tf/drone_frame_id", string_t),
        ConfigurationEntry("/tf/mmwave_frame_id", string_t),
    });
}

}  // namespace

/*****************************************************************************/
// Implementation
/*****************************************************************************/

PowerlineMapperNode::PowerlineMapperNode(
    const std::string & node_name, 
    const std::string & node_namespace,
    const rclcpp::NodeOptions & options
) : rclcpp_lifecycle::LifecycleNode(
    node_name, 
    node_namespace,
    options
) {
    auto set_logger_level = [this](int severity) {
        const rcutils_ret_t ret = rcutils_logging_set_logger_level(this->get_logger().get_name(), severity);
        if (ret != RCUTILS_RET_OK) {
            RCLCPP_WARN(this->get_logger(), "Failed to set logger level, rcutils_ret_t=%d", static_cast<int>(ret));
        }
    };

	const char * log_level_env = std::getenv("PL_MAPPER_LOG_LEVEL");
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

    powerline_pub_ = this->create_publisher<iii_drone_interfaces::msg::Powerline>(
        "powerline", 
        10
    );
    points_est_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "points_est",
        10
    );
    transformed_points_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "transformed_points", 
        10
    );
    projected_points_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "projected_points", 
        10
    );

    system_command_clients_callback_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive
    );

    hough_transformer_command_client_ = this->create_client<iii_drone_interfaces::srv::SystemCommand>(
        "/perception/hough_transformer/command",
        rclcpp::ServicesQoS(),
        system_command_clients_callback_group_
    );

    pl_dir_computer_command_client_ = this->create_client<iii_drone_interfaces::srv::SystemCommand>(
        "/perception/pl_dir_computer/command",
        rclcpp::ServicesQoS(),
        system_command_clients_callback_group_
    );

    state_pub_ = this->create_publisher<iii_drone_interfaces::msg::StringStamped>(
        "state", 
        10
    );

    state_pub_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1000), 
        [this]() {
            auto msg = std::make_unique<iii_drone_interfaces::msg::StringStamped>();
            msg->stamp = this->now();
            
            switch(pl_mapper_state_) {
                case pl_mapper_state_running:
                    msg->data = "Running";
                    break;
                case pl_mapper_state_paused:
                    msg->data = "Paused";
                    break;
                case pl_mapper_state_frozen:
                    msg->data = "Frozen";
                    break;
                default:
                case pl_mapper_state_idle:
                    msg->data = "Idle";
                    break;
            }

            if (state_pub_->is_activated()) state_pub_->publish(std::move(msg));

            checkMmWaveStall();
        }
    );

    RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::PowerlineMapperNode(): PL mapper ready");

}

void PowerlineMapperNode::checkMmWaveStall() {

    // Runs on the 1 Hz state timer: a radar stream that stops while RUNNING
    // is logged once, its return once.
    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    const bool running = pl_mapper_state_ == pl_mapper_state_running;
    if (!running) {
        mmwave_was_running_ = false;
        mmwave_stall_reported_ = false;
        return;
    }
    if (!mmwave_was_running_) {
        mmwave_was_running_ = true;
        mmwave_running_since_steady_ns_ = now_ns;
        waiting_for_direction_reported_ = false;
    }
    const int64_t last_ns = std::max<int64_t>(last_mmwave_receipt_steady_ns_, mmwave_running_since_steady_ns_);
    const double age_s = static_cast<double>(now_ns - last_ns) * 1e-9;
    if (age_s > 2.0 && !mmwave_stall_reported_) {
        mmwave_stall_reported_ = true;
        RCLCPP_WARN(  // log: edge mmwave_stall_reported_
            this->get_logger(), "pl_mapper: no mmWave point cloud for %.1f s while running", age_s);
    } else if (age_s <= 2.0 && mmwave_stall_reported_) {
        mmwave_stall_reported_ = false;
        RCLCPP_INFO(  // log: edge mmwave_stall_reported_
            this->get_logger(), "pl_mapper: mmWave point cloud resumed");
    }

}

PowerlineMapperNode::~PowerlineMapperNode() {

    RCLCPP_DEBUG(this->get_logger(), "PowerlineMapperNode::~PowerlineMapperNode(): Destroying PL mapper");

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn 
PowerlineMapperNode::on_configure(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::on_configure(): Configuring PL mapper");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_configure(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "PowerlineMapperNode::on_configure(): Failed to configure parent class."
        );
        return parent_return;
    }

    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_configure(): Initializing configurator object"
    );

    configurator_ = std::make_shared<iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>>(
        this,
        "pl_mapper"
    );
    DeclareManagedParameters(*configurator_);
    configurator_->validate();

    {
        std::string body_filter_error;
        const std::vector<double> boxes =
            configurator_->GetParameter("/perception/pl_mapper/body_exclusion_boxes").as_double_array();
        const auto body_filter = BodyExclusionFilter::FromFlat(boxes, body_filter_error);
        if (!body_filter) {
            RCLCPP_ERROR(
                this->get_logger(),
                "PowerlineMapperNode::on_configure(): /perception/pl_mapper/body_exclusion_boxes is invalid: %s",
                body_filter_error.c_str()
            );
            configurator_.reset();
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::FAILURE;
        }
        // iii-parameter-cache: /perception/pl_mapper/body_exclusion_boxes rebuilt on change by currentBodyFilter
        body_filter_ = *body_filter;
        body_filter_source_ = boxes;
        RCLCPP_INFO(
            this->get_logger(),
            "PowerlineMapperNode::on_configure(): %zu body exclusion box(es) in the drone frame",
            body_filter_.boxes().size()
        );
    }

    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_configure(): Setting internal state"
    );

    pl_mapper_state_ = configurator_->GetParameter("/perception/begin_running").as_bool() ? pl_mapper_state_running : pl_mapper_state_idle;
    pl_direction_ready_ = false;

    // Tf:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_configure(): Setting up tf2 buffer and listener"
    );

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    transform_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PowerlineMapperNode::on_cleanup(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::on_cleanup(): Cleaning up PL mapper");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_cleanup(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "PowerlineMapperNode::on_cleanup(): Failed to cleanup parent class."
        );
        return parent_return;
    }

    // Tf:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_cleanup(): Cleaning up tf2 buffer and listener"
    );

    transform_listener_.reset();
    transform_listener_ = nullptr;

    tf_buffer_->clear();
    tf_buffer_.reset();
    tf_buffer_ = nullptr;

    // Configurator:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_cleanup(): Cleaning up configurator object"
    );

    configurator_.reset();
    configurator_ = nullptr;

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PowerlineMapperNode::on_activate(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::on_activate(): Activating PL mapper");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_activate(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "PowerlineMapperNode::on_activate(): Failed to activate parent class."
        );
        return parent_return;
    }

    // Powerline object:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_activate(): Initializing powerline object"
    );

    powerline_ = std::make_shared<Powerline>(
        configurator_->GetConfiguration("powerline"),
        tf_buffer_
    );

    // Subscribers:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_activate(): Initializing subscribers"
    );

    pl_direction_sub_ = this->create_subscription<geometry_msgs::msg::QuaternionStamped>(
        "/perception/pl_dir_computer/powerline_direction_quat", 
        10, 
        std::bind(
            &PowerlineMapperNode::plDirectionCallback, 
            this, 
            std::placeholders::_1
        )
    );

    mmwave_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/sensor/mmwave/points", 
        10, 
        std::bind(
            &PowerlineMapperNode::mmWaveCallback, 
            this,
            std::placeholders::_1
        )
    );

    // PL mapper command service:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_activate(): Creating PL mapper command service"
    );

    pl_mapper_command_srv_ = this->create_service<iii_drone_interfaces::srv::PLMapperCommand>(
        "pl_mapper_command", 
        std::bind(
            &PowerlineMapperNode::plMapperCommandCallback, 
            this, 
            std::placeholders::_1, 
            std::placeholders::_2
        )
    );

    // Prediction timer:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_activate(): Setting up prediction timer"
    );

    std::chrono::milliseconds predict_callback_ms(
        configurator_->GetParameter("/perception/pl_mapper/predict_callback_period_ms").as_int()
    );

    pl_predict_timer_ = this->create_wall_timer(
        predict_callback_ms, 
        std::bind(
            &PowerlineMapperNode::predictCallback, 
            this
        )
    );

    // Getting initial transforms:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_activate(): Getting initial transforms"
    );

    geometry_msgs::msg::TransformStamped mmw_tf;

    const std::string drone_frame_id = configurator_->GetParameter("/tf/drone_frame_id").as_string();
    const std::string mmwave_frame_id = configurator_->GetParameter("/tf/mmwave_frame_id").as_string();

    rclcpp::Rate tf_poll_rate(std::chrono::milliseconds(500));

    const auto tf_wait_start = std::chrono::steady_clock::now();
    const auto tf_wait_deadline = tf_wait_start + kMmwaveTransformWaitTimeout;

    bool mmw_tf_found = false;
    std::string last_tf_error = "no lookup attempted";

    while(rclcpp::ok()) {

        try {

            mmw_tf = tf_buffer_->lookupTransform(
                drone_frame_id, 
                mmwave_frame_id, 
                tf2::TimePointZero
            );

            mmw_tf_found = true;

            break;

        } catch(tf2::TransformException & ex) {

            last_tf_error = ex.what();

            RCLCPP_DEBUG(
                this->get_logger(), 
                "Could not get mmWave transform, frame drone to iwr6843_frame, trying again..."
            );

        }

        if (std::chrono::steady_clock::now() >= tf_wait_deadline) {
            break;
        }

        tf_poll_rate.sleep();

    }

    if (!mmw_tf_found) {

        const double waited_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - tf_wait_start
        ).count();

        if (rclcpp::ok()) {
            RCLCPP_ERROR(
                this->get_logger(),
                "PowerlineMapperNode::on_activate(): Static transform '%s' -> '%s' did not appear within "
                "%.1f s (waited %.1f s); the drone/mmWave static transform from the tf entity is missing. "
                "Last tf2 error: %s. Failing activation.",
                drone_frame_id.c_str(),
                mmwave_frame_id.c_str(),
                std::chrono::duration<double>(kMmwaveTransformWaitTimeout).count(),
                waited_s,
                last_tf_error.c_str()
            );
        } else {
            RCLCPP_ERROR(
                this->get_logger(),
                "PowerlineMapperNode::on_activate(): Shutdown requested while waiting %.1f s for static "
                "transform '%s' -> '%s'. Failing activation.",
                waited_s,
                drone_frame_id.c_str(),
                mmwave_frame_id.c_str()
            );
        }

        // Undo what this activation created so the node returns to a clean
        // Inactive state and a later activate retry starts from scratch.
        // Mirrors on_deactivate(); on_cleanup() only needs the tf objects and
        // the configurator, which on_configure() owns and are left in place.
        pl_predict_timer_->cancel();
        pl_predict_timer_.reset();

        pl_mapper_command_srv_.reset();

        pl_direction_sub_.reset();
        mmwave_sub_.reset();

        powerline_.reset();

        // Deactivate the managed lifecycle publishers activated by the
        // parent on_activate() above.
        (void) rclcpp_lifecycle::LifecycleNode::on_deactivate(state);

        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::FAILURE;

    }

    tf2::fromMsg(mmw_tf.transform, drone_from_mmwave_);


    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PowerlineMapperNode::on_deactivate(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::on_deactivate(): Deactivating PL mapper");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_deactivate(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "PowerlineMapperNode::on_deactivate(): Failed to deactivate parent class."
        );
        return parent_return;
    }

    // Prediction timer:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_deactivate(): Stopping prediction timer"
    );

    pl_predict_timer_->cancel();
    pl_predict_timer_.reset();
    pl_predict_timer_ = nullptr;

    // PL mapper command service:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_deactivate(): Stopping PL mapper command service"
    );

    pl_mapper_command_srv_->clear_on_new_request_callback();
    pl_mapper_command_srv_.reset();
    pl_mapper_command_srv_ = nullptr;

    //Subscribers:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_deactivate(): Cleaning up publishers and subscribers"
    );

    pl_direction_sub_->clear_on_new_message_callback();
    pl_direction_sub_.reset();
    pl_direction_sub_ = nullptr;

    mmwave_sub_->clear_on_new_message_callback();
    mmwave_sub_.reset();
    mmwave_sub_ = nullptr;

    // Powerline object:
    RCLCPP_DEBUG(
        this->get_logger(), 
        "PowerlineMapperNode::on_deactivate(): Cleaning up powerline object"
    );

    powerline_.reset();
    powerline_ = nullptr;

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PowerlineMapperNode::on_shutdown(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::on_shutdown(): Shutting down PL mapper");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_shutdown(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "PowerlineMapperNode::on_shutdown(): Failed to shutdown parent class."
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

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PowerlineMapperNode::on_error(const rclcpp_lifecycle::State & state) {
    // ERROR, not FATAL: the process lives on (FATAL is for a process end).
    RCLCPP_ERROR(
        this->get_logger(),
        "PowerlineMapperNode: lifecycle error from state %s; see the preceding error",
        state.label().c_str());

    return rclcpp_lifecycle::LifecycleNode::on_error(state);

}

// log: per-request (the PL mapper command service)
void PowerlineMapperNode::plMapperCommandCallback(
    const std::shared_ptr<iii_drone_interfaces::srv::PLMapperCommand::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::PLMapperCommand::Response> response
) {

    auto send_system_command = [this](
        bool start_nstop,
        rclcpp::Client<iii_drone_interfaces::srv::SystemCommand>::SharedPtr command_client,
        bool reset = false
    ) {

        if (!command_client->wait_for_service(std::chrono::seconds(1))) {
            // An exception here ended the mapper process (the executor's
            // spin rethrows it). The mapper's own state still follows the
            // command; the missing node is reported.
            RCLCPP_ERROR(
                this->get_logger(),
                "PowerlineMapperNode::plMapperCommandCallback(): %s service not available; the command did not reach it",
                command_client->get_service_name()
            );

            return;

        }

        auto req = std::make_shared<iii_drone_interfaces::srv::SystemCommand::Request>();
        req->command = reset
            ? req->SYSTEM_COMMAND_START_RESET
            : (start_nstop ? req->SYSTEM_COMMAND_START : req->SYSTEM_COMMAND_STOP);

        (void) command_client->async_send_request(req);

        return;

    };

    pl_mapper_state_t previous_state = pl_mapper_state_;

    if (request->pl_mapper_cmd.reset) {
        // Close the ingestion gate before requesting an asynchronous reset of
        // the direction computer.  It will reopen only on a subsequent
        // measured-direction publication.
        pl_direction_ready_ = false;
    }

    RCLCPP_DEBUG(this->get_logger(), "PowerlineMapperNode::plMapperCommandCallback(): Received command");

    if (request->pl_mapper_cmd.command == iii_drone_interfaces::msg::PLMapperCommand::PL_MAPPER_CMD_START) {

        RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::plMapperCommandCallback(): Starting PL mapper");

        send_system_command(
            true,
            hough_transformer_command_client_
        );
        
        send_system_command(
            true,
            pl_dir_computer_command_client_,
            request->pl_mapper_cmd.reset
        );

        pl_mapper_state_ = pl_mapper_state_running;
        response->pl_mapper_ack = iii_drone_interfaces::srv::PLMapperCommand::Response::PL_MAPPER_ACK_SUCCESS;

    } else if (request->pl_mapper_cmd.command == iii_drone_interfaces::msg::PLMapperCommand::PL_MAPPER_CMD_STOP) {

        RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::plMapperCommandCallback(): Stopping PL mapper");

        send_system_command(
            false,
            hough_transformer_command_client_
        );
        
        send_system_command(
            false,
            pl_dir_computer_command_client_
        );

        pl_mapper_state_ = pl_mapper_state_idle;
        response->pl_mapper_ack = iii_drone_interfaces::srv::PLMapperCommand::Response::PL_MAPPER_ACK_SUCCESS;

        last_measurement_ns_ = 0;
        publishPowerline(
            Powerline(
                configurator_->GetConfiguration("powerline"),
                tf_buffer_
            ),
            EstimateForState(pl_mapper_state_idle)
        );

    } else if (request->pl_mapper_cmd.command == iii_drone_interfaces::msg::PLMapperCommand::PL_MAPPER_CMD_PAUSE) {

        RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::plMapperCommandCallback(): Pausing PL mapper");

        send_system_command(
            true,
            hough_transformer_command_client_
        );
        
        send_system_command(
            true,
            pl_dir_computer_command_client_
        );

        pl_mapper_state_ = pl_mapper_state_paused;
        response->pl_mapper_ack = iii_drone_interfaces::srv::PLMapperCommand::Response::PL_MAPPER_ACK_SUCCESS;

    } else if (request->pl_mapper_cmd.command == iii_drone_interfaces::msg::PLMapperCommand::PL_MAPPER_CMD_FREEZE) {

        RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::plMapperCommandCallback(): Freezing PL mapper");

        send_system_command(
            false,
            hough_transformer_command_client_
        );
        
        send_system_command(
            false,
            pl_dir_computer_command_client_
        );

        pl_mapper_state_ = pl_mapper_state_frozen;
        response->pl_mapper_ack = iii_drone_interfaces::srv::PLMapperCommand::Response::PL_MAPPER_ACK_SUCCESS;

    } else {

        RCLCPP_WARN(this->get_logger(), "PowerlineMapperNode::plMapperCommandCallback(): Invalid command");

        response->pl_mapper_ack = iii_drone_interfaces::srv::PLMapperCommand::Response::PL_MAPPER_ACK_INVALID_CMD;

        return;

    }

    if (ResetOnCommand(
            request->pl_mapper_cmd.reset,
            ToMapperState(previous_state),
            ToMapperState(pl_mapper_state_))) {

        RCLCPP_DEBUG(this->get_logger(), "PowerlineMapperNode::plMapperCommandCallback(): Resetting PL mapper");

        powerline_->Reset();
        last_measurement_ns_ = 0;

    }

}

void PowerlineMapperNode::predictCallback() {

    RCLCPP_DEBUG(this->get_logger(), "PowerlineMapperNode::predictCallback(): Running predict step");

    pl_mapper_state_t pl_mapper_state = pl_mapper_state_;

    bool only_orientation = false;

    switch(pl_mapper_state) {

        case pl_mapper_state_idle:
            return;

        case pl_mapper_state_frozen:
            only_orientation = true;
            [[fallthrough]];
        case pl_mapper_state_running:
        case pl_mapper_state_paused: {

            geometry_msgs::msg::TransformStamped tf;

            try {

                tf = tf_buffer_->lookupTransform(
                    configurator_->GetParameter("/tf/world_frame_id").as_string(), 
                    configurator_->GetParameter("/tf/drone_frame_id").as_string(), 
                    tf2::TimePointZero
                );

            } catch(tf2::TransformException & ex) {

                double missing_s = 0.0;
                if (
                    tf_missing_.Observe(true, std::chrono::steady_clock::now(), missing_s)
                    == iii_drone::utils::SustainedCondition::Edge::Began
                ) {
                    RCLCPP_WARN(  // log: edge tf_missing_
                        this->get_logger(),
                        "pl_mapper: TF world->drone unavailable for %.1f s: %s; lines not predicted",
                        missing_s, ex.what());
                }

                return;

            }

            double missing_s = 0.0;
            if (
                tf_missing_.Observe(false, std::chrono::steady_clock::now(), missing_s)
                == iii_drone::utils::SustainedCondition::Edge::Ended
            ) {
                RCLCPP_INFO(  // log: edge tf_missing_
                    this->get_logger(), "pl_mapper: TF world->drone available again after %.1f s", missing_s);
            }

            pose_t drone_pose = poseFromTransformMsg(tf.transform);

            powerline_->UpdateOdometry(
                drone_pose,
                only_orientation
            );

            break;

        }

    }

    const uint8_t estimate = EstimateForState(pl_mapper_state);

    publishPowerline(*powerline_, estimate);

}

void PowerlineMapperNode::mmWaveCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {

    RCLCPP_DEBUG(this->get_logger(), "PowerlineMapperNode::mmWaveCallback(): Received mmWave point cloud, updating powerline");

    if (pl_mapper_state_ != pl_mapper_state_running) {

        return;

    }

    last_mmwave_receipt_steady_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    if (!pl_direction_ready_) {
        if (!waiting_for_direction_reported_.exchange(true)) {
            RCLCPP_INFO(  // log: edge waiting_for_direction_reported_
                this->get_logger(), "pl_mapper: waiting for the powerline direction before using mmWave data");
        }
        RCLCPP_DEBUG(this->get_logger(), "Ignoring mmWave data until powerline direction is initialized");
        return;
    }

    // RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::mmWaveCallback(): Processing %u points", msg->width);

    iii_drone::adapters::PointCloudAdapter pcl_adapter(msg);

    std::vector<point_t> transformed_points;
    std::vector<point_t> projected_points;

    std::vector<point_t> pcl_points = pcl_adapter.points();

    int n_skipped = 0;

    const BodyExclusionFilter & body_filter = currentBodyFilter();

    // Points in the radar frame (the normal case) need no TF per point: the
    // field-of-view check is in that frame, and radar->drone is the static
    // mount cached at activation (drone_from_mmwave_). Returns from the
    // aircraft itself (body_exclusion_boxes, drone frame) are dropped there.
    const auto powerline_configuration = configurator_->GetConfiguration("powerline");
    if (msg->header.frame_id == configurator_->GetParameter("/tf/mmwave_frame_id").as_string()) {
        const RadarScanFilterParameters filter_parameters{
            static_cast<float>(powerline_configuration->GetParameter("/perception/pl_mapper/min_point_dist").as_double()),
            static_cast<float>(powerline_configuration->GetParameter("/perception/pl_mapper/max_point_dist").as_double()),
            static_cast<float>(powerline_configuration->GetParameter("/perception/pl_mapper/view_cone_slope").as_double())
        };
        RadarScanFilterResult filtered = FilterRadarScan(
            pcl_points,
            drone_from_mmwave_,
            filter_parameters,
            body_filter
        );
        n_skipped += filtered.out_of_fov + filtered.body;
        transformed_points = std::move(filtered.kept);
        pcl_points.clear();
    }

    for (size_t i = 0; i < pcl_points.size(); i++) {

        auto line = SingleLine(
            -1,
            pcl_points[i],
            pl_direction_,
            msg->header.frame_id,
            tf_buffer_,
            powerline_configuration
        );

        if(!line.IsInFOV()) {

            // RCLCPP_INFO(this->get_logger(), "PowerlineMapperNode::mmWaveCallback(): Point not in FOV, skipping");

            n_skipped++;

            continue;

        }

        geometry_msgs::msg::PointStamped pt;
        pt.header.frame_id = msg->header.frame_id;
        pt.point = pointMsgFromPoint(pcl_points[i]);

        try {
            pt = tf_buffer_->transform(
                pt, 
                configurator_->GetParameter("/tf/drone_frame_id").as_string()
            );
        } catch (tf2::TransformException & ex) {
            n_skipped++;
            continue;
        }

        point_t transformed_point = pointFromPointMsg(pt.point);

        if (body_filter.Excludes(transformed_point)) {
            n_skipped++;
            continue;
        }

        transformed_points.push_back(transformed_point);

    }   

    projected_points = powerline_->UpdateLines(transformed_points);

    last_measurement_ns_ = rclcpp::Time(msg->header.stamp).nanoseconds();

    RCLCPP_DEBUG(
        this->get_logger(), "skipped %d/%u points (out of FOV, aircraft body or untransformable)",
        n_skipped, msg->width * msg->height);

    powerline_->CleanupLines();

    powerline_->ComputeInterLinePositions();

    if (configurator_->GetParameter("/perception/pl_mapper/use_inter_line_positions").as_bool())
        powerline_->UpdateNonFOVLines();

    publishPoints(
        transformed_points, 
        transformed_points_pub_
    );

    publishPoints(
        projected_points, 
        projected_points_pub_
    );



}

void PowerlineMapperNode::plDirectionCallback(const geometry_msgs::msg::QuaternionStamped::SharedPtr msg) {

    RCLCPP_DEBUG(this->get_logger(), "PowerlineMapperNode::plDirectionCallback(): Received powerline direction, updating powerline");

    if (pl_mapper_state_ != pl_mapper_state_running && pl_mapper_state_ != pl_mapper_state_paused) {

        return;

    }

    quaternion_t quat = quaternionFromQuaternionMsg(msg->quaternion);

    pl_direction_ = quat;
    pl_direction_ready_ = true;

    powerline_->UpdateDirection(quat);
}

iii_drone::perception::MapperState PowerlineMapperNode::ToMapperState(pl_mapper_state_t state) {

    switch (state) {
        case pl_mapper_state_running: return MapperState::running;
        case pl_mapper_state_paused: return MapperState::paused;
        case pl_mapper_state_frozen: return MapperState::frozen;
        case pl_mapper_state_idle:
        default: return MapperState::idle;
    }

}

uint8_t PowerlineMapperNode::EstimateForState(pl_mapper_state_t state) const {

    return PowerlineEstimate(
        ToMapperState(state),
        last_measurement_ns_,
        this->now().nanoseconds(),
        kMeasurementFreshFor
    );

}

const iii_drone::perception::BodyExclusionFilter & PowerlineMapperNode::currentBodyFilter() {

    // A runtime change of the boxes applies from the next scan; a malformed
    // value keeps the boxes in use (the configure step refuses one).
    const std::vector<double> boxes =
        configurator_->GetParameter("/perception/pl_mapper/body_exclusion_boxes").as_double_array();

    if (boxes != body_filter_source_) {
        // iii-parameter-cache: /perception/pl_mapper/body_exclusion_boxes rebuilt on change by currentBodyFilter
        body_filter_source_ = boxes;
        std::string error;
        if (const auto filter = BodyExclusionFilter::FromFlat(boxes, error)) {
            body_filter_ = *filter;
            RCLCPP_INFO(
                this->get_logger(),
                "PowerlineMapperNode: %zu body exclusion box(es) in the drone frame",
                body_filter_.boxes().size()
            );
        } else {
            RCLCPP_ERROR(
                this->get_logger(),
                "PowerlineMapperNode: /perception/pl_mapper/body_exclusion_boxes is invalid (%s); keeping the previous %zu box(es)",
                error.c_str(),
                body_filter_.boxes().size()
            );
        }
    }

    return body_filter_;

}

void PowerlineMapperNode::publishPowerline(const Powerline & powerline, uint8_t estimate) const {

    auto msg = powerline.ToAdapter(true).ToMsg();
    msg.estimate = estimate;
    const int64_t last_measurement_ns = last_measurement_ns_;
    if (last_measurement_ns > 0) {
        msg.last_measurement_stamp = rclcpp::Time(last_measurement_ns, RCL_ROS_TIME);
    }

    iii_drone::adapters::PointCloudAdapter pcl_adapter = powerline.ToPointCloudAdapter(true);

    if (powerline_pub_->is_activated()) powerline_pub_->publish(msg);
    if (points_est_pub_->is_activated()) points_est_pub_->publish(pcl_adapter.ToMsg());

}

void PowerlineMapperNode::publishPoints(
    std::vector<point_t> points, 
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub
) const {

    iii_drone::adapters::PointCloudAdapter pcl_adapter(
        powerline_->stamp(),
        configurator_->GetParameter("/tf/drone_frame_id").as_string(),
        points
    );

    pub->publish(pcl_adapter.ToMsg());

}

int main(int argc, char *argv[]) {

    setvbuf(stdout, NULL, _IONBF, BUFSIZ);
    rclcpp::init(argc, argv);

    iii_drone::utils::MultiThreadedExecutor executor;

    auto node = std::make_shared<PowerlineMapperNode>();

    executor.add_node(node->get_node_base_interface());

    try {
        
        executor.spin();

    } catch(const std::exception& e) {
        RCLCPP_FATAL(node->get_logger(), "PowerlineMapperNode main loop failed: %s", e.what());
        node.reset();

    }
    
	if (rclcpp::ok()) {
		node.reset();
		rclcpp::shutdown();
	}

    return 0;

}
