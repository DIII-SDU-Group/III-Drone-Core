/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <algorithm>
#include <iii_drone_core/perception/hough_transformer_node/hough_transformer_node.hpp>
#include <iii_drone_core/utils/multi_threaded_executor.hpp>

using namespace iii_drone::perception::hough_transformer_node;

namespace {

using LifecycleConfigurator = iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>;
using ParameterType = rclcpp::ParameterType;
using ConfigurationEntry = iii_drone::configuration::configuration_entry_t;

void DeclareManagedParameters(LifecycleConfigurator & configurator)
{
    const auto bool_t = ParameterType::PARAMETER_BOOL;
    const auto int_t = ParameterType::PARAMETER_INTEGER;
    const auto string_t = ParameterType::PARAMETER_STRING;

    configurator.DeclareParameter("/perception/begin_running", bool_t);
    configurator.DeclareParameter("/perception/hough_transformer/canny_low_threshold", int_t);
    configurator.DeclareParameter("/perception/hough_transformer/canny_ratio", int_t);
    configurator.DeclareParameter("/perception/hough_transformer/canny_kernel_size", int_t);
    configurator.DeclareParameter("/perception/hough_transformer/image_transport", string_t);
    configurator.DeclareParameter("/tf/drone_frame_id", string_t);
    configurator.DeclareParameter("/tf/world_frame_id", string_t);
    configurator.DeclareParameter("/tf/cable_gripper_frame_id", string_t);
    configurator.DeclareParameter("/tf/mmwave_frame_id", string_t);

    configurator.CreateConfiguration("hough_transformer", {
        ConfigurationEntry("/perception/hough_transformer/canny_low_threshold", int_t),
        ConfigurationEntry("/perception/hough_transformer/canny_ratio", int_t),
        ConfigurationEntry("/perception/hough_transformer/canny_kernel_size", int_t),
    });
}

}  // namespace

/*****************************************************************************/
// Implementation
/*****************************************************************************/

HoughTransformerNode::HoughTransformerNode(
	const std::string & node_name, 
	const std::string & node_namespace,
	const rclcpp::NodeOptions & options
) : LifecycleNode(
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

	const char * log_level_env = std::getenv("HOUGH_TRANSFORMER_LOG_LEVEL");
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

	// Topics:
	cable_yaw_publisher_ = this->create_publisher<std_msgs::msg::Float32>(
		"cable_yaw_angle", 
		10
	);

	status_pub_ = this->create_publisher<iii_drone_interfaces::msg::StringStamped>(
		"status", 
		10
	);

	status_timer_ = this->create_wall_timer(
		std::chrono::seconds(1), 
		[this](){
			if (running_) {

				auto msg = iii_drone_interfaces::msg::StringStamped();
				msg.stamp = this->now();
				msg.data = running_ ? "Running" : "Stopped";
				if (status_pub_->is_activated()) status_pub_->publish(msg);

			}
			checkCameraStall();
		}
	);

}

HoughTransformerNode::~HoughTransformerNode() {

	RCLCPP_INFO(this->get_logger(),  "Shutting down hough transformer node..");

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn HoughTransformerNode::on_configure(
	const rclcpp_lifecycle::State & state
) {

	RCLCPP_INFO(
		this->get_logger(), 
		"HoughTransformerNode::on_configure()"
	);

	CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_configure(state);

	if (parent_return != CallbackReturn::SUCCESS) {
		RCLCPP_ERROR(
			this->get_logger(), 
			"Failed to configure parent class."
		);
		return parent_return;
	}

	// Configurator object
	configurator_ = std::make_shared<iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>>(this, "hough_transformer");
	DeclareManagedParameters(*configurator_);
	configurator_->validate();

	// HoughTransformer object
	hough_transformer_ = std::make_shared<HoughTransformer>(
		configurator_->GetConfiguration("hough_transformer")
	);

	return CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn HoughTransformerNode::on_cleanup(
	const rclcpp_lifecycle::State & state
) {

	RCLCPP_INFO(
		this->get_logger(), 
		"HoughTransformerNode::on_cleanup()"
	);

	CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_cleanup(state);

	if (parent_return != CallbackReturn::SUCCESS) {
		RCLCPP_ERROR(
			this->get_logger(), 
			"Failed to cleanup parent class."
		);
		return parent_return;
	}

	RCLCPP_DEBUG(
		this->get_logger(), 
		"Cleaning up hough transformer object..."
	);

	hough_transformer_.reset();
	hough_transformer_ = nullptr;

	RCLCPP_DEBUG(
		this->get_logger(),
		"Cleaning up configurator object..."
	);

	configurator_.reset();
	configurator_ = nullptr;

	RCLCPP_DEBUG(
		this->get_logger(),
		"Finished cleaning up."
	);

	return CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn HoughTransformerNode::on_activate(
	const rclcpp_lifecycle::State & state
) {

	RCLCPP_INFO(
		this->get_logger(), 
		"HoughTransformerNode::on_activate()"
	);

	CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_activate(state);

	if (parent_return != CallbackReturn::SUCCESS) {
		RCLCPP_ERROR(
			this->get_logger(), 
			"Failed to activate parent class."
		);
		return parent_return;
	}

	const std::string image_transport =
		configurator_->GetParameter("/perception/hough_transformer/image_transport").as_string();
	if (image_transport != "compressed" && image_transport != "raw") {
		RCLCPP_ERROR(
			this->get_logger(),
			"HoughTransformerNode::on_activate(): unsupported image_transport '%s' (expected raw or compressed)",
			image_transport.c_str()
		);
		return CallbackReturn::FAILURE;
	}

	command_service_ = this->create_service<iii_drone_interfaces::srv::SystemCommand>(
		"command",
		std::bind(
			&HoughTransformerNode::commandCallback, 
			this, 
			std::placeholders::_1, 
			std::placeholders::_2
		)
	);

	running_ = configurator_->GetParameter("/perception/begin_running").as_bool();
	setCameraSubscribed(running_);

	return CallbackReturn::SUCCESS;

}

void HoughTransformerNode::setCameraSubscribed(bool subscribed) {

	// The camera only matters while running: a stopped node received and
	// deserialized every frame to drop it (C9, 2026-10-06).
	std::lock_guard<std::mutex> lock(camera_subscription_mutex_);
	if (!subscribed) {
		camera_subscription_.reset();
		compressed_camera_subscription_.reset();
		return;
	}
	if (camera_subscription_ || compressed_camera_subscription_) {
		return;
	}

	rclcpp::QoS qos = rclcpp::QoS(rclcpp::KeepLast(1));
	qos.best_effort();
	qos.durability_volatile();

	const std::string image_transport =
		configurator_->GetParameter("/perception/hough_transformer/image_transport").as_string();
	if (image_transport == "compressed") {
		compressed_camera_subscription_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
			"/sensor/cable_camera/image_raw/compressed",
			qos,
			std::bind(
				&HoughTransformerNode::onCompressedCameraMsg,
				this,
				std::placeholders::_1
			)
		);
	} else {
		camera_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
			"/sensor/cable_camera/image_raw",	
			qos,
			std::bind(
				&HoughTransformerNode::onCameraMsg, 
				this, 
				std::placeholders::_1
			)
		);
	}

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn HoughTransformerNode::on_deactivate(
	const rclcpp_lifecycle::State & state
) {

	RCLCPP_INFO(
		this->get_logger(), 
		"HoughTransformerNode::on_deactivate()"
	);

	CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_deactivate(state);

	if (parent_return != CallbackReturn::SUCCESS) {
		RCLCPP_ERROR(
			this->get_logger(), 
			"Failed to deactivate parent class."
		);
		return parent_return;
	}

	setCameraSubscribed(false);

	command_service_->clear_on_new_request_callback();
	command_service_.reset();
	command_service_ = nullptr;

	return CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn HoughTransformerNode::on_shutdown(
	const rclcpp_lifecycle::State & state
) {

	RCLCPP_INFO(
		this->get_logger(), 
		"HoughTransformerNode::on_shutdown()"
	);

	CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_shutdown(state);

	if (parent_return != CallbackReturn::SUCCESS) {
		RCLCPP_ERROR(
			this->get_logger(), 
			"Failed to shutdown parent class."
		);
		return parent_return;
	}

	// Create and start thread detached which sleeps for 1 second, then shuts down rclcpp
	std::thread shutdown_thread([this](){
		std::this_thread::sleep_for(std::chrono::seconds(1));
		rclcpp::shutdown();
	});
	shutdown_thread.detach();

	return CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn HoughTransformerNode::on_error(
	const rclcpp_lifecycle::State & state
) {
	// ERROR, not FATAL: the process lives on (FATAL is for a process end).
    RCLCPP_ERROR(
        this->get_logger(),
        "HoughTransformerNode: lifecycle error from state %s; see the preceding error",
        state.label().c_str());

	return rclcpp_lifecycle::LifecycleNode::on_error(state);

}

// log: per-request (the system command service)
void HoughTransformerNode::commandCallback(
	const std::shared_ptr<iii_drone_interfaces::srv::SystemCommand::Request> request,
	std::shared_ptr<iii_drone_interfaces::srv::SystemCommand::Response> response
) {

	uint8_t cmd = request->command;

	if (cmd == iii_drone_interfaces::srv::SystemCommand::Request::SYSTEM_COMMAND_START) {

		RCLCPP_INFO(
			this->get_logger(), 
			"HoughTransformerNode::commandCallback(): Starting hough transformer node"
		);

		running_ = true;
		setCameraSubscribed(true);

		response->ack = response->SYSTEM_ACK_OK;

	} else if (cmd == iii_drone_interfaces::srv::SystemCommand::Request::SYSTEM_COMMAND_STOP) {

		RCLCPP_INFO(
			this->get_logger(), 
			"HoughTransformerNode::commandCallback(): Stopping hough transformer node"
		);

		running_ = false;
		setCameraSubscribed(false);

		response->ack = response->SYSTEM_ACK_OK;

	} else {

		RCLCPP_WARN(
			this->get_logger(), 
			"HoughTransformerNode::commandCallback(): Unknown command"
		);

		response->ack = response->SYSTEM_ACK_INVALID_CMD;

	}
}

// mmwave message callback function
void HoughTransformerNode::onCameraMsg(const sensor_msgs::msg::Image::SharedPtr _msg){

	if (!running_) {
		return;
	}

	RCLCPP_DEBUG(this->get_logger(), "Received image message, running hough transform...");

	cv_bridge::CvImagePtr cv_ptr;
	try {
		cv_ptr = cv_bridge::toCvCopy(
			_msg,
			_msg->encoding
		);
	} catch (const std::exception & e) {
		// A frame that does not convert is dropped: an exception here would
		// end the executor and the node.
		RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
			"HoughTransformerNode::onCameraMsg(): dropping a frame that does not convert (encoding '%s'): %s",
			_msg->encoding.c_str(), e.what());
		return;
	}

	processImage(cv_ptr->image);
}

void HoughTransformerNode::onCompressedCameraMsg(const sensor_msgs::msg::CompressedImage::SharedPtr msg) {

	if (!running_) {
		return;
	}

	// compressed_image_transport records the original encoding first, e.g.
	// "rgb8; png compressed bgr8": decode back to it so the pixels match the
	// raw path exactly.
	std::string encoding = msg->format.substr(0, msg->format.find(';'));
	encoding.erase(encoding.find_last_not_of(' ') + 1);

	cv_bridge::CvImagePtr cv_ptr;
	try {
		cv_ptr = cv_bridge::toCvCopy(*msg, encoding);
	} catch (const std::exception & e) {
		RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
			"HoughTransformerNode::onCompressedCameraMsg(): dropping a frame that does not decode (format '%s'): %s",
			msg->format.c_str(), e.what());
		return;
	}

	processImage(cv_ptr->image);
}

void HoughTransformerNode::checkCameraStall() {

	const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count();
	if (!running_) {
		was_running_ = false;
		camera_stall_reported_ = false;
		detection_lost_.Reset();
		return;
	}
	if (!was_running_) {
		was_running_ = true;
		running_since_steady_ns_ = now_ns;
	}
	const int64_t last_ns = std::max<int64_t>(last_frame_steady_ns_, running_since_steady_ns_);
	const double age_s = static_cast<double>(now_ns - last_ns) * 1e-9;
	if (age_s > 2.0 && !camera_stall_reported_) {
		camera_stall_reported_ = true;
		RCLCPP_WARN(  // log: edge camera_stall_reported_
			this->get_logger(), "hough_transformer: no camera frame for %.1f s while running", age_s);
	} else if (age_s <= 2.0 && camera_stall_reported_) {
		camera_stall_reported_ = false;
		RCLCPP_INFO(  // log: edge camera_stall_reported_
			this->get_logger(), "hough_transformer: camera frames resumed");
	}

}

void HoughTransformerNode::processImage(const cv::Mat & img) {

	last_frame_steady_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count();

	float angle = 0.0F;
	bool success = false;
	try {
		success = hough_transformer_->ComputeAngle(
			img,
			angle
		);
	} catch (const cv::Exception & e) {
		RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
			"HoughTransformerNode::processImage(): Hough transform failed on a frame: %s", e.what());
		return;
	}

	// A selected, finite line angle is a detection; no line publishes nothing.
	const bool detected = success && std::isfinite(angle);
	double lost_s = 0.0;
	const auto detection_edge = detection_lost_.Observe(!detected, std::chrono::steady_clock::now(), lost_s);
	if (detection_edge == iii_drone::utils::SustainedCondition::Edge::Began) {
		RCLCPP_INFO(  // log: edge detection_lost_
			this->get_logger(), "hough_transformer: no lines detected for %.1f s", lost_s);
	} else if (detection_edge == iii_drone::utils::SustainedCondition::Edge::Ended) {
		RCLCPP_INFO(  // log: edge detection_lost_
			this->get_logger(), "hough_transformer: lines detected again after %.1f s", lost_s);
	}

	if (detected){

		std_msgs::msg::Float32 pl_direction;
		pl_direction.data = angle;
		if (cable_yaw_publisher_->is_activated()) cable_yaw_publisher_->publish(pl_direction);

		// RCLCPP debug published hough angle
		RCLCPP_DEBUG(this->get_logger(), "Hough angle: %f", angle);

	} else {

		// RCLCPP debug no lines detected
		RCLCPP_DEBUG(this->get_logger(), "No lines detected");

	}
}

int main(int argc, char *argv[])
{
	std::cout << "Starting hough_tf_pub node..." << std::endl;
	setvbuf(stdout, NULL, _IONBF, BUFSIZ);
	rclcpp::init(argc, argv);

	iii_drone::utils::MultiThreadedExecutor exec;

	auto node = std::make_shared<HoughTransformerNode>();

	exec.add_node(node->get_node_base_interface());

	try {

		exec.spin();

	} catch (const std::exception & e) {

		RCLCPP_FATAL(node->get_logger(), "HoughTransformerNode main loop failed: %s", e.what());
		node.reset();
	}
	
	if (rclcpp::ok()) {
		node.reset();
		rclcpp::shutdown();
	}

	return 0;
}
