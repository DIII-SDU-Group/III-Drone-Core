// Lifecycle Start/Stop cycles of the maneuver controller's components under
// CPU load (N94).
//
// N87 found that Stop() -> Start() -> Stop() on one CombinedDroneAwarenessHandler
// hung at process exit in about 4 of 10 runs with every CPU busy. The
// maneuver controller's on_deactivate/on_activate run exactly that cycle on
// the same handler whenever Supervision deactivates and reactivates it
// (recovery, restart, stop/start). The handler's odometry ingress runs its own
// executor on its own thread, started by Start() and cancelled and joined by
// Stop(). rclcpp's Executor::cancel() (28.1.x) only clears `spinning` and
// triggers a guard condition; when Stop() came before the new thread had
// entered spin(), spin() set `spinning` again, never returned, and the join
// waited forever (backtrace in the N94 report; executor_thread_test.cpp shows
// the lost cancel deterministically).
//
// Every case here runs under a watchdog: a hang fails the test with the
// process's thread list instead of a ctest timeout. Thread counts come from
// /proc/self/task: a cycle must leave no thread behind.

#include <gtest/gtest.h>

#include <dirent.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <iii_drone_configuration/configuration.hpp>
#include <iii_drone_core/control/combined_drone_awareness_handler.hpp>
#include <iii_drone_core/control/maneuver/maneuver_scheduler.hpp>
#include <iii_drone_core/utils/multi_threaded_executor.hpp>
#include "../ros_test_isolation.hpp"

using namespace std::chrono_literals;
using iii_drone::control::CombinedDroneAwarenessHandler;
using iii_drone::control::Reference;
using iii_drone::control::State;
using iii_drone::control::maneuver::ManeuverScheduler;
using iii_drone::control::maneuver::ManeuverServer;

namespace {

int Cycles(int fallback) {
    const char * value = std::getenv("III_LIFECYCLE_RESTART_CYCLES");
    return value != nullptr ? std::max(1, std::atoi(value)) : fallback;
}

std::vector<std::string> ThreadNames() {
    std::vector<std::string> names;
    DIR * directory = opendir("/proc/self/task");
    if (directory == nullptr) return names;
    while (dirent * entry = readdir(directory)) {
        if (entry->d_name[0] == '.') continue;
        std::ifstream comm(std::string("/proc/self/task/") + entry->d_name + "/comm");
        std::ifstream wchan(std::string("/proc/self/task/") + entry->d_name + "/wchan");
        std::string name, waiting;
        std::getline(comm, name);
        std::getline(wchan, waiting);
        names.push_back(std::string(entry->d_name) + " " + name + " (" + waiting + ")");
    }
    closedir(directory);
    return names;
}

size_t ThreadCount() {
    return ThreadNames().size();
}

// The thread list once at most `expected` threads remain, or after 3 s. A
// thread just joined can still be listed for a moment while the kernel
// finishes its exit (pthread_join returns when its tid is cleared).
std::vector<std::string> SettledThreadNames(size_t expected) {
    auto names = ThreadNames();
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (names.size() > expected && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(20ms);
        names = ThreadNames();
    }
    return names;
}

// The threads in `after` that are not in `before` (by tid), for the message.
std::string NewThreads(const std::vector<std::string> & before, const std::vector<std::string> & after) {
    std::string added;
    for (const auto & thread : after) {
        const std::string tid = thread.substr(0, thread.find(' '));
        bool known = false;
        for (const auto & old : before) known = known || old.substr(0, old.find(' ')) == tid;
        if (!known) added += "\n  " + thread;
    }
    return added;
}

// Runs `body` on a thread of its own and aborts the process, listing its
// threads, if it has not returned within `limit`: a hang must fail visibly.
// III_LIFECYCLE_RESTART_HANG_WAIT_S lengthens the limit (to attach gdb).
void WithinOrAbort(std::chrono::seconds limit, const std::string & what, const std::function<void()> & body) {
    if (const char * wait = std::getenv("III_LIFECYCLE_RESTART_HANG_WAIT_S")) {
        limit = std::max(limit, std::chrono::seconds(std::atoi(wait)));
    }
    std::promise<void> done;
    auto finished = done.get_future();
    std::thread runner([&]() {
        body();
        done.set_value();
    });
    if (finished.wait_for(limit) != std::future_status::ready) {
        std::fprintf(stderr, "HUNG for %lld s: %s\nthreads:\n", static_cast<long long>(limit.count()), what.c_str());
        for (const auto & name : ThreadNames()) std::fprintf(stderr, "  %s\n", name.c_str());
        std::fflush(stderr);
        std::abort();
    }
    runner.join();
}

// Busy threads on every CPU (twice over): the thread a Start() creates then
// waits for a CPU, as on a loaded Pi.
class CpuStress {
public:
    CpuStress() {
        const unsigned count = std::max(2U, std::thread::hardware_concurrency()) * 2U;
        for (unsigned i = 0; i < count; ++i) {
            threads_.emplace_back([this]() {
                volatile uint64_t spin = 0;
                while (!stop_.load(std::memory_order_relaxed)) ++spin;
            });
        }
    }
    ~CpuStress() {
        stop_ = true;
        for (auto & thread : threads_) thread.join();
    }
private:
    std::atomic<bool> stop_{false};
    std::vector<std::thread> threads_;
};

rclcpp::Parameter ControllerParameter(const std::string & name) {
    if (name.rfind("/tf/", 0) == 0) return rclcpp::Parameter(name, std::string("frame"));
    if (name.find("cable_latch_confirm_min_frames") != std::string::npos) return rclcpp::Parameter(name, 4);
    if (name.find("cable_latch_confirm_min_duration_s") != std::string::npos) return rclcpp::Parameter(name, 2.5);
    if (name.find("cable_latch_use_closed_window") != std::string::npos) return rclcpp::Parameter(name, false);
    if (name.find("use_gripper_status_condition") != std::string::npos) return rclcpp::Parameter(name, false);
    if (name.find("maneuver_queue_size") != std::string::npos) return rclcpp::Parameter(name, 10);
    if (name.find("_ms") != std::string::npos) return rclcpp::Parameter(name, 20);
    if (name.find("window_size") != std::string::npos) return rclcpp::Parameter(name, 5);
    if (name.find("ground_estimate_max_rise_m") != std::string::npos) return rclcpp::Parameter(name, 1.0);
    if (name.find("_timeout_s") != std::string::npos) return rclcpp::Parameter(name, 1.0);
    return rclcpp::Parameter(name, 0.5);
}

iii_drone::configuration::Configuration::SharedPtr ControllerConfiguration(const std::string & name) {
    std::vector<iii_drone::configuration::configuration_entry_t> entries;
    for (const char * parameter : {
            "/control/maneuver_controller/combined_drone_awareness_pub_period_ms",
            "/control/maneuver_controller/ground_estimate_update_period_ms",
            "/control/maneuver_controller/ground_estimate_window_size",
            "/control/maneuver_controller/ground_estimate_max_rise_m",
            "/control/maneuver_controller/landed_altitude_threshold",
            "/control/maneuver_controller/on_cable_max_euc_distance",
            "/control/maneuver_controller/use_gripper_status_condition",
            "/control/maneuver_controller/cable_latch_confirm_min_frames",
            "/control/maneuver_controller/cable_latch_confirm_min_duration_s",
            "/control/maneuver_controller/cable_latch_use_closed_window",
            "/control/maneuver_controller/maneuver_queue_size",
            "/control/maneuver_controller/maneuver_publish_period_ms",
            "/control/maneuver_controller/maneuver_execution_period_ms",
            "/control/maneuver_controller/maneuver_completion_token_acquisition_timeout_s",
            "/control/maneuver_controller/maneuver_register_update_timeout_s",
            "/control/maneuver_controller/maneuver_start_timeout_s",
            "/control/maneuver_controller/reference_stream_timeout_ms",
            "/tf/cable_gripper_frame_id", "/tf/drone_frame_id",
            "/tf/ground_frame_id", "/tf/world_frame_id"}) {
        entries.push_back({parameter, ControllerParameter(parameter).get_type()});
    }
    return std::make_shared<iii_drone::configuration::Configuration>(name, entries, ControllerParameter);
}

// Registered as cable takeoff: the scheduler casts its hover, hover-on-cable,
// fly-to and follow-path servers to their own classes, not this one.
class TestManeuverServer final : public ManeuverServer {
public:
    explicit TestManeuverServer(rclcpp_lifecycle::LifecycleNode * node)
    : ManeuverServer(node, nullptr, "cable_takeoff", 1, 1) {}
    bool CanExecuteManeuver(
        const iii_drone::control::maneuver::Maneuver &,
        const iii_drone::adapters::CombinedDroneAwarenessAdapter &) const override { return true; }
    iii_drone::adapters::CombinedDroneAwarenessAdapter ExpectedAwarenessAfterExecution(
        const iii_drone::control::maneuver::Maneuver &) override { return {}; }
    iii_drone::control::maneuver::maneuver_type_t maneuver_type() const override {
        return iii_drone::control::maneuver::MANEUVER_TYPE_CABLE_TAKEOFF;
    }
    void startExecution(iii_drone::control::maneuver::Maneuver &) override {}
    bool canCancel() override { return true; }
    Reference computeReference(const State &) override { return Reference(); }
    bool hasSucceeded(iii_drone::control::maneuver::Maneuver &) override { return false; }
    bool hasFailed(iii_drone::control::maneuver::Maneuver &) override { return false; }
    void publishResultAndFinalize(iii_drone::control::maneuver::Maneuver &, maneuver_result_type_t) override {}
    void registerReferenceCallbackOnSuccess(const iii_drone::control::maneuver::Maneuver &) override {}
};

// PX4 at rate: status, local position and odometry every 4 ms, so the
// odometry ingress has work whenever a Stop() comes.
class FakePx4Stream {
public:
    explicit FakePx4Stream(const std::string & name) {
        node_ = std::make_shared<rclcpp::Node>(name + "_px4");
        rclcpp::QoS qos(rclcpp::KeepLast(1));
        qos.best_effort().transient_local();
        status_ = node_->create_publisher<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status_v1", qos);
        odometry_ = node_->create_publisher<px4_msgs::msg::VehicleOdometry>("/fmu/out/vehicle_odometry", qos);
        local_ = node_->create_publisher<px4_msgs::msg::VehicleLocalPosition>("/fmu/out/vehicle_local_position", qos);
        thread_ = std::thread([this]() {
            uint64_t us = 1000000;
            while (running_) {
                us += 4000;
                px4_msgs::msg::VehicleStatus status;
                status.timestamp = us;
                status.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
                status_->publish(status);
                px4_msgs::msg::VehicleLocalPosition local;
                local.timestamp = local.timestamp_sample = us;
                local.xy_valid = local.z_valid = local.v_xy_valid = local.v_z_valid = true;
                local.ref_timestamp = 1000;
                local_->publish(local);
                px4_msgs::msg::VehicleOdometry odometry;
                odometry.timestamp = odometry.timestamp_sample = us;
                odometry.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED;
                odometry.q = {1.0f, 0.0f, 0.0f, 0.0f};
                odometry_->publish(odometry);
                std::this_thread::sleep_for(4ms);
            }
        });
    }
    ~FakePx4Stream() {
        running_ = false;
        thread_.join();
    }
private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr status_;
    rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_;
    rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_;
    std::atomic<bool> running_{true};
    std::thread thread_;
};

// The maneuver controller's parts on one lifecycle node, with the node's own
// multi-threaded executor (iii_drone::utils, as in the controller's main).
class Controller {
public:
    explicit Controller(const std::string & name, bool with_scheduler) {
        node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(name);
        configuration_ = ControllerConfiguration(name);
        awareness_ = std::make_shared<CombinedDroneAwarenessHandler>(
            configuration_, std::make_shared<tf2_ros::Buffer>(node_->get_clock()), node_.get());
        if (with_scheduler) {
            scheduler_ = std::make_unique<ManeuverScheduler>(
                node_.get(), awareness_, configuration_,
                node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
        }
        job_timer_ = node_->create_wall_timer(2ms, [this]() {
            std::function<void()> job;
            {
                std::lock_guard<std::mutex> lock(job_mutex_);
                job.swap(job_);
            }
            if (job) job();
        });
        executor_ = std::make_shared<iii_drone::utils::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
        executor_->add_node(node_->get_node_base_interface());
    }

    ~Controller() {
        stopSpinning();
        // on_cleanup's order: the scheduler, then the awareness handler.
        scheduler_.reset();
        awareness_.reset();
    }

    void startSpinning() {
        if (spinner_.joinable()) return;
        spun_out_ = false;
        spinner_ = std::thread([this]() {
            executor_->spin();
            spun_out_ = true;
        });
    }
    void stopSpinning() {
        if (!spinner_.joinable()) return;
        // The node's executor stops with its process context in the
        // controller; here the cancel is re-sent until spin() has returned.
        while (!spun_out_) {
            executor_->cancel();
            std::this_thread::sleep_for(10ms);
        }
        spinner_.join();
    }

    // Runs `body` as a callback of the node's default (MutuallyExclusive)
    // group while the node spins: where the controller's lifecycle services
    // run its transitions, never beside the handler's default-group
    // callbacks (which use what Stop() resets). A timer made with the node,
    // like the lifecycle services, takes the job: an entity added for each
    // job from this thread could wait on a wake-up the middleware loses.
    void onExecutor(const std::function<void()> & body) {
        if (!spinner_.joinable()) {
            body();
            return;
        }
        auto done = std::make_shared<std::promise<void>>();
        auto finished = done->get_future();
        {
            std::lock_guard<std::mutex> lock(job_mutex_);
            job_ = [body, done]() {
                body();
                done->set_value();
            };
        }
        finished.wait();
    }

    void activate() { onExecutor([this]() { activateHere(); }); }
    void deactivate() { onExecutor([this]() { deactivateHere(); }); }
    void startAwareness() { onExecutor([this]() { awareness_->Start(); }); }
    void stopAwareness() { onExecutor([this]() { awareness_->Stop(); }); }

    // ManeuverControllerNode::on_activate / on_deactivate, in their order.
    void activateHere() {
        awareness_->Start();
        if (scheduler_) {
            scheduler_->Start();
            scheduler_->RegisterManeuverServer(
                iii_drone::control::maneuver::MANEUVER_TYPE_CABLE_TAKEOFF,
                std::make_shared<TestManeuverServer>(node_.get()));
        }
    }
    void deactivateHere() {
        if (scheduler_) {
            scheduler_->UnregisterManeuverServer(iii_drone::control::maneuver::MANEUVER_TYPE_CABLE_TAKEOFF);
            scheduler_->Stop();
        }
        awareness_->Stop();
    }

    CombinedDroneAwarenessHandler & awareness() { return *awareness_; }

private:
    rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
    iii_drone::configuration::Configuration::SharedPtr configuration_;
    CombinedDroneAwarenessHandler::SharedPtr awareness_;
    std::unique_ptr<ManeuverScheduler> scheduler_;
    std::shared_ptr<iii_drone::utils::MultiThreadedExecutor> executor_;
    std::thread spinner_;
    std::atomic<bool> spun_out_{true};
    rclcpp::TimerBase::SharedPtr job_timer_;
    std::mutex job_mutex_;
    std::function<void()> job_;
};

class LifecycleRestart : public ::testing::Test {
protected:
    void SetUp() override { iii_drone_test::IsolatedInit(); }
    void TearDown() override { rclcpp::shutdown(); }
};

}  // namespace

// N87's reproducer: the node's executor stopped first (a transition runs on
// it), then Stop(), Start() and the destructor's Stop(), with every CPU busy.
// Before the fix about 4 in 10 of these hung in the destructor's Stop().
TEST_F(LifecycleRestart, AwarenessStopStartStopThenDestroyUnderLoad) {
    CpuStress stress;
    const int runs = Cycles(20);
    for (int run = 0; run < runs; ++run) {
        WithinOrAbort(60s, "awareness Stop/Start/Stop/destroy run " + std::to_string(run), [&]() {
            Controller controller("lifecycle_restart_n87_" + std::to_string(run), false);
            controller.awareness().Start();
            controller.startSpinning();
            std::this_thread::sleep_for(20ms);
            controller.stopSpinning();
            controller.awareness().Stop();
            controller.awareness().Start();
            // ~Controller: the handler's destructor runs the last Stop().
        });
    }
}

// Start() and Stop() back to back many times: the cycle that loses a cancel
// when the new ingress thread has not reached spin() yet. Nothing spins the
// node; every Stop() must still end its thread, and none may be left.
TEST_F(LifecycleRestart, AwarenessBackToBackCyclesLeaveNoThreadUnderLoad) {
    Controller controller("lifecycle_restart_back_to_back", false);
    controller.awareness().Start();
    controller.awareness().Stop();
    const auto baseline = ThreadNames();
    {
        CpuStress stress;
        const int cycles = Cycles(300);
        WithinOrAbort(240s, "awareness back-to-back cycles", [&]() {
            for (int cycle = 0; cycle < cycles; ++cycle) {
                controller.awareness().Start();
                controller.awareness().Stop();
            }
        });
    }
    const auto after = SettledThreadNames(baseline.size());
    EXPECT_EQ(after.size(), baseline.size()) << "new threads:" << NewThreads(baseline, after);
}

// The maneuver controller's activate/deactivate (awareness handler,
// scheduler, a registered maneuver server) in random orders, including a
// second Start() or Stop() (refused, logged), while the node's executor
// spins and PX4 data streams in. Each transition runs on the node's executor
// in the default group, as the lifecycle service runs it in the controller.
// No hang, no thread left behind.
TEST_F(LifecycleRestart, ControllerCyclesInAnyOrderLeaveNoThreadUnderLoad) {
    FakePx4Stream px4("lifecycle_restart_any_order");
    Controller controller("lifecycle_restart_any_order", true);
    controller.startSpinning();
    controller.activate();
    std::this_thread::sleep_for(100ms);
    controller.deactivate();
    std::this_thread::sleep_for(100ms);
    const size_t baseline = ThreadCount();
    {
        CpuStress stress;
        std::mt19937 random(94);
        const int cycles = Cycles(300);
        WithinOrAbort(240s, "controller activate/deactivate cycles", [&]() {
            bool active = false;
            for (int cycle = 0; cycle < cycles; ++cycle) {
                switch (random() % 4) {
                    case 0:  // activate, deactivate at once
                        if (!active) { controller.activate(); controller.deactivate(); }
                        break;
                    case 1:  // toggle, with time for ingress traffic
                        if (active) controller.deactivate(); else controller.activate();
                        active = !active;
                        std::this_thread::sleep_for(std::chrono::milliseconds(random() % 30));
                        break;
                    case 2:  // a second Start() or Stop() of the handler is refused
                        if (active) controller.startAwareness(); else controller.stopAwareness();
                        break;
                    default:  // deactivate, activate at once (Supervision's recovery)
                        if (active) { controller.deactivate(); controller.activate(); }
                        break;
                }
            }
            if (active) controller.deactivate();
        });
    }
    EXPECT_EQ(SettledThreadNames(baseline).size(), baseline);
    WithinOrAbort(60s, "controller teardown", [&]() { controller.stopSpinning(); });
}
