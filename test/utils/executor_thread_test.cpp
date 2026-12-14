// iii_drone::utils::ExecutorThread and CancelUntilSpinEnds (N94).
//
// rclcpp's Executor::cancel() (28.1.x) is lost when it comes before the
// spinning thread has entered spin(): spin() sets `spinning` again and runs
// on. The first test shows that upstream behaviour deterministically (the
// root cause of the awareness handler's Stop() hang); the others show that
// ExecutorThread::Stop() ends the spin in that order too, and that
// Start()/Stop() cycles under load leave no thread behind.

#include <gtest/gtest.h>

#include <dirent.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <iii_drone_core/utils/executor_thread.hpp>
#include "../ros_test_isolation.hpp"

using namespace std::chrono_literals;
using iii_drone::utils::CancelUntilSpinEnds;
using iii_drone::utils::ExecutorSpinSignal;
using iii_drone::utils::ExecutorThread;

namespace {

size_t ThreadCount() {
    size_t count = 0;
    DIR * directory = opendir("/proc/self/task");
    if (directory == nullptr) return 0;
    while (dirent * entry = readdir(directory)) {
        if (entry->d_name[0] != '.') ++count;
    }
    closedir(directory);
    return count;
}

// The thread count once at most `expected` remain, or after 3 s: a thread
// just joined can still be listed while the kernel finishes its exit.
size_t SettledThreadCount(size_t expected) {
    size_t count = ThreadCount();
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (count > expected && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(20ms);
        count = ThreadCount();
    }
    return count;
}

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

class ExecutorThreadTest : public ::testing::Test {
protected:
    void SetUp() override {
        iii_drone_test::IsolatedInit();
        node_ = std::make_shared<rclcpp::Node>("executor_thread_test");
        group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
        rclcpp::SubscriptionOptions options;
        options.callback_group = group_;
        subscription_ = node_->create_subscription<std_msgs::msg::String>(
            "executor_thread_test", 10, [this](std_msgs::msg::String::SharedPtr) { ++received_; }, options);
    }
    void TearDown() override {
        subscription_.reset();
        node_.reset();
        rclcpp::shutdown();
    }

    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executorWithGroup() {
        auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        executor->add_callback_group(group_, node_->get_node_base_interface());
        return executor;
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp::CallbackGroup::SharedPtr group_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
    std::atomic<int> received_{0};
};

}  // namespace

// The upstream behaviour behind the hang: a cancel() before spin() is lost.
// One cancel then join() (the pre-N94 Stop()) would wait forever here;
// CancelUntilSpinEnds re-sends it and ends the spin.
TEST_F(ExecutorThreadTest, ACancelBeforeSpinIsLostUpstreamAndCancelUntilSpinEndsEndsIt) {
    auto executor = executorWithGroup();
    ExecutorSpinSignal signal;
    executor->cancel();  // the Stop() that came first
    std::thread spinner([executor, &signal]() {
        executor->spin();
        signal.MarkSpinEnded();
    });
    EXPECT_FALSE(signal.WaitForSpinEnd(500ms)) << "rclcpp now keeps a cancel before spin(): revisit N94";
    EXPECT_TRUE(executor->is_spinning());

    std::promise<int> cancels;
    auto result = cancels.get_future();
    std::thread stopper([&]() {
        cancels.set_value(CancelUntilSpinEnds(
            *executor, signal, rclcpp::get_logger("executor_thread_test"), "test", "lost-cancel")); });
    ASSERT_EQ(result.wait_for(5s), std::future_status::ready) << "CancelUntilSpinEnds did not end the spin";
    EXPECT_GE(result.get(), 1);
    stopper.join();
    spinner.join();
    executor->remove_callback_group(group_);
}

// Stop() right after Start(), 500 times with every CPU busy: the
// thread often has not reached spin() yet. Every Stop() returns and joins.
TEST_F(ExecutorThreadTest, StopRightAfterStartAlwaysEndsTheThreadUnderLoad) {
    {
        ExecutorThread warm_up(node_->get_logger(), "test", "warm-up");
        auto executor = executorWithGroup();
        warm_up.Start(executor);
        warm_up.Stop();
        executor->remove_callback_group(group_);
    }
    const size_t baseline = ThreadCount();
    int multi_cancel_stops = 0;
    {
        CpuStress stress;
        std::promise<void> done;
        auto finished = done.get_future();
        std::thread runner([&]() {
            ExecutorThread thread(node_->get_logger(), "test", "cycle");
            for (int cycle = 0; cycle < 500; ++cycle) {
                auto executor = executorWithGroup();
                thread.Start(executor);
                if (thread.Stop() > 1) ++multi_cancel_stops;
                executor->remove_callback_group(group_);
            }
            done.set_value();
        });
        ASSERT_EQ(finished.wait_for(300s), std::future_status::ready) << "an ExecutorThread::Stop() hung";
        runner.join();
    }
    EXPECT_EQ(SettledThreadCount(baseline), baseline);
    // Informational: how often the first cancel was lost (the old hang).
    RecordProperty("stops_needing_a_resent_cancel", multi_cancel_stops);
}

// Start() twice and Stop() twice are no-ops; the destructor stops a running
// thread; messages are handled while it runs.
TEST_F(ExecutorThreadTest, RepeatedCallsAndDestructionAreSafe) {
    auto publisher_node = std::make_shared<rclcpp::Node>("executor_thread_test_publisher");
    auto publisher = publisher_node->create_publisher<std_msgs::msg::String>("executor_thread_test", 10);
    auto receive = [&]() {
        const int before = received_.load();
        const auto deadline = std::chrono::steady_clock::now() + 10s;
        while (received_ == before && std::chrono::steady_clock::now() < deadline) {
            publisher->publish(std_msgs::msg::String());
            std::this_thread::sleep_for(10ms);
        }
        return received_.load() > before;
    };
    {
        // Warm-up: discovery and the middleware's own threads exist before the
        // baseline is taken.
        ExecutorThread warm_up(node_->get_logger(), "test", "warm-up");
        auto executor = executorWithGroup();
        warm_up.Start(executor);
        EXPECT_TRUE(receive());
        warm_up.Stop();
        executor->remove_callback_group(group_);
    }
    const size_t baseline = ThreadCount();
    {
        ExecutorThread thread(node_->get_logger(), "test", "repeat");
        EXPECT_EQ(thread.Stop(), 0);
        auto executor = executorWithGroup();
        thread.Start(executor);
        thread.Start(executor);
        EXPECT_TRUE(thread.running());
        EXPECT_TRUE(receive());
        EXPECT_GE(thread.Stop(), 1);
        EXPECT_FALSE(thread.running());
        EXPECT_EQ(thread.Stop(), 0);
        executor->remove_callback_group(group_);
        auto second = executorWithGroup();
        thread.Start(second);
        EXPECT_TRUE(receive());
        // ~ExecutorThread stops it; the group stays added to a dead executor.
    }
    EXPECT_EQ(SettledThreadCount(baseline), baseline);
}

// A callback that does not return holds Stop(): it waits (and WARNs after
// 1 s) rather than leaving the thread running, and returns once it does.
TEST_F(ExecutorThreadTest, StopWaitsForARunningCallback) {
    std::atomic<bool> in_callback{false};
    std::atomic<bool> release{false};
    auto slow_group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    auto timer = node_->create_wall_timer(1ms, [&]() {
        in_callback = true;
        while (!release) std::this_thread::sleep_for(1ms);
    }, slow_group);
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_callback_group(slow_group, node_->get_node_base_interface());
    ExecutorThread thread(node_->get_logger(), "test", "slow-callback");
    thread.Start(executor);
    while (!in_callback) std::this_thread::sleep_for(1ms);
    auto stop = std::async(std::launch::async, [&]() { return thread.Stop(); });
    EXPECT_EQ(stop.wait_for(1500ms), std::future_status::timeout);
    timer->cancel();
    release = true;
    ASSERT_EQ(stop.wait_for(5s), std::future_status::ready);
    EXPECT_GE(stop.get(), 2);
    executor->remove_callback_group(slow_group);
}
