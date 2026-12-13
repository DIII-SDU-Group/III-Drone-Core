/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_core/control/trajectory_generator_client.hpp>
#include <iii_drone_interfaces/msg/maneuver_reason_code.hpp>

using namespace iii_drone::control;
using namespace iii_drone::adapters;
using namespace iii_drone::utils;
using namespace iii_drone::configuration;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

TrajectoryGeneratorClient::TrajectoryGeneratorClient(
    rclcpp_lifecycle::LifecycleNode * node,
    Configuration::SharedPtr parameters,
    rclcpp::CallbackGroup::SharedPtr callback_group
) : node_(node),
    configuration_(parameters) {

    RCLCPP_DEBUG(node_->get_logger(), "TrajectoryGeneratorClient::TrajectoryGeneratorClient(): Initializing.");

    // callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    callback_group_ = callback_group;

    // Create service client
    client_ = node_->create_client<iii_drone_interfaces::srv::ComputeReferenceTrajectory>(
        "/control/trajectory_generator/compute_reference_trajectory",
        rclcpp::ServicesQoS(),
        callback_group_
    );

    // Wait for service
    while (!client_->wait_for_service(std::chrono::seconds(1))) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(node_->get_logger(), "Interrupted while waiting for the service. Exiting.");
            return;
        }
        RCLCPP_INFO(node_->get_logger(), "Compute reference trajectory service not available, waiting again...");
    }

    Reset();

}

TrajectoryGeneratorClient::~TrajectoryGeneratorClient() {

    // A response can still arrive for a request sent before destruction.
    callback_lifetime_.Close();

    RCLCPP_DEBUG(node_->get_logger(), "TrajectoryGeneratorClient::~TrajectoryGeneratorClient(): Destructing.");

}

void TrajectoryGeneratorClient::Reset(const State & state) {

    RCLCPP_DEBUG(
        node_->get_logger(), 
        "TrajectoryGeneratorClient::Reset(): Resetting trajectory generator client."
    );

    Reference reference(state);

    auto history = std::make_shared<History<ReferenceTrajectoryAdapter>>(1);
    history->Store(ReferenceTrajectoryAdapter(reference));

    std::lock_guard<std::mutex> lock(trajectory_state_mutex_);
    ++trajectory_request_generation_;
    reference_trajectory_adapter_history_ = std::move(history);
    last_request_success_ = true;
    last_error_message_ = std::string();
    last_error_code_ = std::string();
    last_plan_summary_ = std::string();
    busy_ = false;
    done_ = false;

}

void TrajectoryGeneratorClient::Cancel() {

    std::lock_guard<std::mutex> lock(trajectory_state_mutex_);
    ++trajectory_request_generation_;
    last_request_success_ = true;
    last_error_message_ = std::string();
    last_error_code_ = std::string();
    busy_ = false;
    done_ = false;

}

Reference TrajectoryGeneratorClient::ComputeReference(
    const State & state,
    const Reference & reference,
    bool set_reference,
    bool reset,
    trajectory_mode_t trajectory_mode
) {

    if (reset) {

        Reset(state);

    }

    if (!busy()) {
        ComputeReferenceTrajectoryBlocking(
            state,
            reference,
            set_reference,
            reset,
            trajectory_mode,
            configuration_->GetParameter("/control/maneuver_controller/generate_trajectories_poll_period_ms").as_int()
        );
    } else {
        RCLCPP_WARN(
            node_->get_logger(),
            "TrajectoryGeneratorClient::ComputeReference(): Previous blocking trajectory request is still busy; reusing latest reference trajectory."
        );
    }

    return GetReferenceTrajectory().references()[0];

}

Reference TrajectoryGeneratorClient::ComputeReference(
    const Reference & start_reference,
    const Reference & reference,
    bool set_reference,
    bool reset,
    trajectory_mode_t trajectory_mode
) {

    if (reset) {
        auto history = std::make_shared<History<ReferenceTrajectoryAdapter>>(1);
        history->Store(ReferenceTrajectoryAdapter(start_reference));
        std::lock_guard<std::mutex> lock(trajectory_state_mutex_);
        ++trajectory_request_generation_;
        reference_trajectory_adapter_history_ = std::move(history);
        last_request_success_ = true;
        last_error_message_ = std::string();
        last_error_code_ = std::string();
        busy_ = false;
        done_ = false;
    }

    if (!busy()) {
        ComputeReferenceTrajectoryBlocking(
            start_reference,
            reference,
            set_reference,
            reset,
            trajectory_mode,
            configuration_->GetParameter("/control/maneuver_controller/generate_trajectories_poll_period_ms").as_int()
        );
    } else {
        RCLCPP_WARN(
            node_->get_logger(),
            "TrajectoryGeneratorClient::ComputeReference(): Previous blocking trajectory request is still busy; reusing latest reference trajectory."
        );
    }

    if (!last_request_success_) {
        throw std::runtime_error(last_error_message_.Load());
    }

    return GetReferenceTrajectory().references()[0];

}

void TrajectoryGeneratorClient::ComputeReferenceTrajectoryAsync(
    const State & state,
    const Reference & reference,
    bool set_reference,
    bool reset,
    trajectory_mode_t trajectory_mode,
    std::optional<double> altitude_floor_m
) {

    std::uint64_t request_generation;
    {
        std::lock_guard<std::mutex> lock(trajectory_state_mutex_);
        if (busy_) {

            std::string error_message = "TrajectoryGeneratorClient::ComputeReferenceTrajectoryAsync(): Trajectory generator is busy.";

            RCLCPP_ERROR(node_->get_logger(), error_message.c_str());

            throw std::runtime_error(error_message);

        }

        busy_ = true;
        done_ = false;
        last_request_success_ = true;
        last_error_message_ = "";
        last_error_code_ = std::string();
        request_generation = ++trajectory_request_generation_;
    }

    // Create request
    auto request = std::make_shared<iii_drone_interfaces::srv::ComputeReferenceTrajectory::Request>();

    // Set request
    request->state = StateAdapter(state).ToMsg();
    request->reference = ReferenceAdapter(reference).ToMsg();
    request->use_start_reference = false;
    request->start_reference = ReferenceAdapter(Reference(state)).ToMsg();

    request->set_reference = set_reference;
    request->reset = reset;

    request->trajectory_mode.mode = trajectory_mode;
    request->has_altitude_floor = altitude_floor_m.has_value();
    request->altitude_floor_m = altitude_floor_m.value_or(0.0);

    // Send request
    auto future = client_->async_send_request(
        request,
        [this, request_generation, lifetime = callback_lifetime_.token()](
            rclcpp::Client<iii_drone_interfaces::srv::ComputeReferenceTrajectory>::SharedFuture response_future
        ) {
            const auto alive = lifetime.Enter();
            if (!alive.owns_lock()) return;
            serviceResultCallback(response_future, request_generation);
        }
    );

    {
        std::lock_guard<std::mutex> lock(trajectory_state_mutex_);
        if (request_generation == trajectory_request_generation_) {
            future_ = future.future;
        }
    }

}

void TrajectoryGeneratorClient::ComputeReferenceTrajectoryAsync(
    const Reference & start_reference,
    const Reference & reference,
    bool set_reference,
    bool reset,
    trajectory_mode_t trajectory_mode
) {

    std::uint64_t request_generation;
    {
        std::lock_guard<std::mutex> lock(trajectory_state_mutex_);
        if (busy_) {

        std::string error_message = "TrajectoryGeneratorClient::ComputeReferenceTrajectoryAsync(): Trajectory generator is busy.";

        RCLCPP_ERROR(node_->get_logger(), error_message.c_str());

        throw std::runtime_error(error_message);

        }

        busy_ = true;
        done_ = false;
        last_request_success_ = true;
        last_error_message_ = "";
        last_error_code_ = std::string();
        request_generation = ++trajectory_request_generation_;
    }

    auto request = std::make_shared<iii_drone_interfaces::srv::ComputeReferenceTrajectory::Request>();

    request->state = StateAdapter(State(
        start_reference.position(),
        start_reference.velocity(),
        start_reference.yaw(),
        iii_drone::types::vector_t(0.0, 0.0, start_reference.yaw_rate()),
        start_reference.stamp()
    )).ToMsg();
    request->reference = ReferenceAdapter(reference).ToMsg();
    request->use_start_reference = true;
    request->start_reference = ReferenceAdapter(start_reference).ToMsg();

    request->set_reference = set_reference;
    request->reset = reset;
    request->trajectory_mode.mode = trajectory_mode;

    auto future = client_->async_send_request(
        request,
        [this, request_generation, lifetime = callback_lifetime_.token()](
            rclcpp::Client<iii_drone_interfaces::srv::ComputeReferenceTrajectory>::SharedFuture response_future
        ) {
            const auto alive = lifetime.Enter();
            if (!alive.owns_lock()) return;
            serviceResultCallback(response_future, request_generation);
        }
    );

    {
        std::lock_guard<std::mutex> lock(trajectory_state_mutex_);
        if (request_generation == trajectory_request_generation_) {
            future_ = future.future;
        }
    }

}

bool TrajectoryGeneratorClient::ComputeReferenceTrajectoryBlocking(
    const State & state,
    const Reference & reference,
    bool set_reference,
    bool reset,
    trajectory_mode_t trajectory_mode,
    unsigned int poll_period_ms
) {

    ComputeReferenceTrajectoryAsync(
        state, 
        reference, 
        set_reference, 
        reset, 
        trajectory_mode
    );

    rclcpp::Time wait_start_time = node_->now();

    while (!done()) {

        rclcpp::sleep_for(std::chrono::milliseconds(poll_period_ms));

        if (node_->now() - wait_start_time > rclcpp::Duration::from_nanoseconds(configuration_->GetParameter("/control/maneuver_controller/generate_trajectories_timeout_ms").as_int() * 1e6)) {

            RCLCPP_WARN(
                node_->get_logger(),
                "TrajectoryGeneratorClient::ComputeReferenceTrajectoryBlocking(): Timed out waiting for blocking trajectory generation after %ld ms. Reusing latest reference trajectory.",
                configuration_->GetParameter("/control/maneuver_controller/generate_trajectories_timeout_ms").as_int()
            );

            return false;

        }

    }

    if (!last_request_success_) {
        throw std::runtime_error(last_error_message_.Load());
    }

    return true;

}

bool TrajectoryGeneratorClient::ComputeReferenceTrajectoryBlocking(
    const Reference & start_reference,
    const Reference & reference,
    bool set_reference,
    bool reset,
    trajectory_mode_t trajectory_mode,
    unsigned int poll_period_ms
) {

    ComputeReferenceTrajectoryAsync(
        start_reference,
        reference,
        set_reference,
        reset,
        trajectory_mode
    );

    rclcpp::Time wait_start_time = node_->now();

    while (!done()) {

        rclcpp::sleep_for(std::chrono::milliseconds(poll_period_ms));

        if (node_->now() - wait_start_time > rclcpp::Duration::from_nanoseconds(configuration_->GetParameter("/control/maneuver_controller/generate_trajectories_timeout_ms").as_int() * 1e6)) {

            RCLCPP_WARN(
                node_->get_logger(),
                "TrajectoryGeneratorClient::ComputeReferenceTrajectoryBlocking(): Timed out waiting for blocking trajectory generation after %ld ms. Reusing latest reference trajectory.",
                configuration_->GetParameter("/control/maneuver_controller/generate_trajectories_timeout_ms").as_int()
            );

            return false;

        }

    }

    if (!last_request_success_) {
        throw std::runtime_error(last_error_message_.Load());
    }

    return true;

}

ReferenceTrajectory TrajectoryGeneratorClient::GetReferenceTrajectory() const {

    History<ReferenceTrajectoryAdapter>::SharedPtr history;
    {
        std::lock_guard<std::mutex> lock(trajectory_state_mutex_);
        history = reference_trajectory_adapter_history_;
    }
    if (!history || history->empty()) {
        throw std::runtime_error("TrajectoryGeneratorClient::GetReferenceTrajectory(): no trajectory is available");
    }
    ReferenceTrajectory ref_traj = (*history)[0].reference_trajectory();

    return ref_traj;

}

bool TrajectoryGeneratorClient::busy() const {

    return busy_;

}

bool TrajectoryGeneratorClient::done() const {

    return done_;

}

bool TrajectoryGeneratorClient::lastRequestSucceeded() const {

    return last_request_success_;

}

std::string TrajectoryGeneratorClient::lastPlanSummary() const {
    return last_plan_summary_.Load();
}

std::string TrajectoryGeneratorClient::lastErrorMessage() const {

    return last_error_message_.Load();

}

std::string TrajectoryGeneratorClient::lastErrorCode() const {
    return last_error_code_.Load();
}

// log: per-request (one trajectory request)
void TrajectoryGeneratorClient::serviceResultCallback(
    rclcpp::Client<iii_drone_interfaces::srv::ComputeReferenceTrajectory>::SharedFuture future,
    std::uint64_t request_generation
) {

    // Get response
    auto response = future.get();

    // Check if response is valid
    if (!response) {

        std::string error_message = "TrajectoryGeneratorClient::serviceResultCallback(): Service response is invalid.";

        RCLCPP_ERROR(node_->get_logger(), error_message.c_str());

        throw std::runtime_error(error_message);

    }

    std::lock_guard<std::mutex> lock(trajectory_state_mutex_);
    if (request_generation != trajectory_request_generation_) {
        RCLCPP_DEBUG(
            node_->get_logger(),
            "TrajectoryGeneratorClient::serviceResultCallback(): Ignoring superseded trajectory response generation %lu (active %lu).",
            static_cast<unsigned long>(request_generation),
            static_cast<unsigned long>(trajectory_request_generation_)
        );
        return;
    }

    const bool has_references = !response->reference_trajectory.references.empty();
    const bool response_success = response->success && has_references;
    last_request_success_ = response_success;
    last_error_message_ = response->success && !has_references ?
        "TrajectoryGeneratorClient::serviceResultCallback(): Successful response contained no references." :
        (!response_success && response->error_message.empty() ?
            "TrajectoryGeneratorClient::serviceResultCallback(): Trajectory generation failed." :
            response->error_message);
    last_error_code_ = response_success ? std::string() :
        (response->reason_code.empty() ? iii_drone_interfaces::msg::ManeuverReasonCode::PLANNER_FAILED
                                       : response->reason_code);
    if (!response->plan_summary.empty()) {
        last_plan_summary_ = response->plan_summary;
    }
    if (response_success) {
        // A failed or empty replan must not overwrite this generation's last
        // usable trajectory.
        ReferenceTrajectoryAdapter reference_trajectory_adapter(response->reference_trajectory);
        reference_trajectory_adapter_history_->Store(reference_trajectory_adapter);
    }

    busy_ = false;
    done_ = true;

}
