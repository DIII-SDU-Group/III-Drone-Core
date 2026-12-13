#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/experimental/executors/events_executor/events_executor.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <iii_drone_core/utils/multi_threaded_executor.hpp>
#include "../ros_test_isolation.hpp"

using namespace std::chrono_literals;

/*
 * Entities (timers, subscriptions, services) created or destroyed on a node
 * from a thread other than the one blocked in its executor's wait (N96;
 * docs/runtime-launch-and-node-graph.md section 5).
 *
 * Wait-set executors (III's MultiThreadedExecutor in every C++ node, rclcpp's
 * SingleThreadedExecutor on the ingress threads, rclcpp's
 * MultiThreadedExecutor) service such an entity in every interleaving.
 * rclcpp 28.1.x adds the entity to its callback group, then triggers the
 * node's and the group's notify guard conditions, which the executor waits
 * on. A trigger is latched until a wait reports it: rmw_fastrtps's rmw_wait
 * resets a guard condition only after it has seen it set and reported it
 * ready, and returns at once when one was set before the wait began. Each
 * rebuild drops entities destroyed since the last one before it adds new ones
 * (Executor::collect_entities, ros2/rclcpp#2180), so an entity whose handle
 * reuses a destroyed entity's address is added as well.
 *
 * rclcpp 28.1.x's EventsExecutor (the flight recorder) does not drop the
 * destroyed entities first: its collection is keyed by the entities' rcl
 * handle addresses, and an entity created after another was destroyed, at
 * the address the destroyed one had, is taken for the old one and never
 * serviced. Entities it only gains while it spins are serviced. The flight
 * recorder never destroys an entity while it spins, and
 * test_executor_rules.py keeps every other process off the EventsExecutor.
 *
 * III_ENTITY_WAKEUP_TRIALS scales the stress loops (default 60 per executor
 * and entity type); III_ENTITY_WAKEUP_EXECUTORS (e.g. "0,2") narrows the
 * executors by their index in ExecutorKind.
 */

namespace {

enum class ExecutorKind { CoreMulti2, CoreMulti4, RclcppSingle, RclcppMulti2, Events };

std::string Name(ExecutorKind kind) {
    switch (kind) {
        case ExecutorKind::CoreMulti2: return "iii MultiThreadedExecutor (2 threads)";
        case ExecutorKind::CoreMulti4: return "iii MultiThreadedExecutor (4 threads)";
        case ExecutorKind::RclcppSingle: return "rclcpp SingleThreadedExecutor";
        case ExecutorKind::RclcppMulti2: return "rclcpp MultiThreadedExecutor (2 threads)";
        case ExecutorKind::Events: return "rclcpp EventsExecutor";
    }
    return "?";
}

size_t Threads(ExecutorKind kind) {
    switch (kind) {
        case ExecutorKind::CoreMulti2: return 2;
        case ExecutorKind::CoreMulti4: return 4;
        case ExecutorKind::RclcppMulti2: return 2;
        default: return 1;
    }
}

std::shared_ptr<rclcpp::Executor> MakeExecutor(ExecutorKind kind) {
    switch (kind) {
        case ExecutorKind::CoreMulti2:
            return std::make_shared<iii_drone::utils::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
        case ExecutorKind::CoreMulti4:
            return std::make_shared<iii_drone::utils::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
        case ExecutorKind::RclcppSingle:
            return std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        case ExecutorKind::RclcppMulti2:
            return std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
        case ExecutorKind::Events:
            return std::make_shared<rclcpp::experimental::executors::EventsExecutor>();
    }
    return nullptr;
}

std::vector<ExecutorKind> Chosen(const std::vector<ExecutorKind> & kinds) {
    const char * value = std::getenv("III_ENTITY_WAKEUP_EXECUTORS");
    if (value == nullptr || *value == '\0') return kinds;
    std::vector<ExecutorKind> chosen;
    std::stringstream list(value);
    std::string item;
    while (std::getline(list, item, ',')) {
        const auto kind = static_cast<ExecutorKind>(std::atoi(item.c_str()));
        if (std::find(kinds.begin(), kinds.end(), kind) != kinds.end()) chosen.push_back(kind);
    }
    return chosen;
}

std::vector<ExecutorKind> WaitSetExecutors() {
    return Chosen({ExecutorKind::CoreMulti2, ExecutorKind::CoreMulti4, ExecutorKind::RclcppSingle,
                   ExecutorKind::RclcppMulti2});
}

std::vector<ExecutorKind> AllExecutors() {
    return Chosen({ExecutorKind::CoreMulti2, ExecutorKind::CoreMulti4, ExecutorKind::RclcppSingle,
                   ExecutorKind::RclcppMulti2, ExecutorKind::Events});
}

int Trials() {
    if (const char * value = std::getenv("III_ENTITY_WAKEUP_TRIALS")) {
        const int trials = std::atoi(value);
        if (trials > 0) return trials;
    }
    return 60;
}

// Far above any latency seen under load (tens of ms); a lost wake-up is
// never serviced at all.
constexpr auto kTimerBound = 2s;
// Subscriptions and services first need discovery inside the process.
constexpr auto kDiscoveryBound = 5s;
constexpr auto kNever = std::chrono::nanoseconds::max();

bool WaitFor(const std::function<bool()> & done, std::chrono::nanoseconds bound) {
    const auto deadline = std::chrono::steady_clock::now() + bound;
    while (!done()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(200us);
    }
    return true;
}

std::string Ms(std::chrono::nanoseconds latency) {
    if (latency == kNever) return "never";
    std::ostringstream out;
    out << std::chrono::duration<double, std::milli>(latency).count() << " ms";
    return out.str();
}

/// An executor spinning on a thread of its own; Stop() ends it even if its
/// cancel() came before spin() (N94).
class Spinner {
public:
    Spinner(std::shared_ptr<rclcpp::Executor> executor) : executor_(std::move(executor)) {}
    ~Spinner() { Stop(); }

    void Start() {
        thread_ = std::thread([this]() {
            executor_->spin();
            done_ = true;
        });
    }

    void Stop() {
        if (!thread_.joinable()) return;
        while (!done_) {
            executor_->cancel();
            WaitFor([this]() { return done_.load(); }, 50ms);
        }
        thread_.join();
    }

private:
    std::shared_ptr<rclcpp::Executor> executor_;
    std::thread thread_;
    std::atomic<bool> done_{false};
};

/// A node under test spinning in its executor, and a probe node on its own
/// executor that publishes to it and calls its services. Entities are made
/// from the calling (test) thread, which is never an executor thread.
class Harness {
public:
    Harness(ExecutorKind kind, const std::string & name)
    : node_(std::make_shared<rclcpp::Node>(name)),
      probe_(std::make_shared<rclcpp::Node>(name + "_probe")),
      executor_(MakeExecutor(kind)),
      probe_executor_(std::make_shared<rclcpp::executors::SingleThreadedExecutor>()),
      spinner_(executor_),
      probe_spinner_(probe_executor_) {
        executor_->add_node(node_);
        probe_executor_->add_node(probe_);
    }

    ~Harness() { Stop(); }

    void Spin() {
        spinner_.Start();
        probe_spinner_.Start();
        // Lets every executor thread reach its wait: an idle node then blocks
        // with no timeout, and only a notify can wake it.
        std::this_thread::sleep_for(200ms);
    }

    void Stop() {
        spinner_.Stop();
        probe_spinner_.Stop();
    }

    /// Creates a timer; how long until its first call. Destroys it after.
    std::chrono::nanoseconds TimerLatency(rclcpp::CallbackGroup::SharedPtr group = nullptr) {
        auto fired = std::make_shared<std::atomic<bool>>(false);
        const auto created = std::chrono::steady_clock::now();
        auto timer = node_->create_wall_timer(5ms, [fired]() { fired->store(true); }, group);
        const bool ok = WaitFor([&]() { return fired->load(); }, kTimerBound);
        const auto latency = std::chrono::steady_clock::now() - created;
        timer.reset();
        return ok ? latency : kNever;
    }

    /// Creates a subscription and publishes until it takes a message; how
    /// long that took. Destroys it after, unless `keep` takes it.
    std::chrono::nanoseconds SubscriptionLatency(
        rclcpp::CallbackGroup::SharedPtr group = nullptr,
        std::vector<rclcpp::SubscriptionBase::SharedPtr> * keep = nullptr) {
        const std::string topic = "entity_wakeup_" + std::to_string(++counter_);
        auto publisher = probe_->create_publisher<std_msgs::msg::Empty>(topic, rclcpp::QoS(10).reliable());
        auto received = std::make_shared<std::atomic<bool>>(false);
        rclcpp::SubscriptionOptions options;
        options.callback_group = group;
        const auto created = std::chrono::steady_clock::now();
        auto subscription = node_->create_subscription<std_msgs::msg::Empty>(
            topic, rclcpp::QoS(10).reliable(),
            [received](std_msgs::msg::Empty::ConstSharedPtr) { received->store(true); },
            options);
        const auto deadline = created + kDiscoveryBound;
        while (!received->load() && std::chrono::steady_clock::now() < deadline) {
            publisher->publish(std_msgs::msg::Empty());
            std::this_thread::sleep_for(2ms);
        }
        const auto latency = std::chrono::steady_clock::now() - created;
        if (keep != nullptr) keep->push_back(subscription);
        return received->load() ? latency : kNever;
    }

    /// Creates a service; how long until the probe's call to it is answered.
    /// Destroys it after.
    std::chrono::nanoseconds ServiceLatency(rclcpp::CallbackGroup::SharedPtr group = nullptr) {
        const std::string name = "entity_wakeup_srv_" + std::to_string(++counter_);
        auto client = probe_->create_client<std_srvs::srv::Trigger>(name);
        const auto created = std::chrono::steady_clock::now();
        auto service = node_->create_service<std_srvs::srv::Trigger>(
            name,
            [](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response) {
                response->success = true;
            },
            rclcpp::ServicesQoS(), group);
        if (!client->wait_for_service(kDiscoveryBound)) return kNever;
        auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>()).future.share();
        const bool ok = future.wait_until(created + kDiscoveryBound) == std::future_status::ready &&
            future.get()->success;
        const auto latency = std::chrono::steady_clock::now() - created;
        return ok ? latency : kNever;
    }

    rclcpp::Node::SharedPtr node() { return node_; }

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Node::SharedPtr probe_;
    std::shared_ptr<rclcpp::Executor> executor_;
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> probe_executor_;
    Spinner spinner_;
    Spinner probe_spinner_;
    int counter_ = 0;
};

/// The worst latency and the losses of one entity type.
struct Tally {
    std::chrono::nanoseconds worst{0};
    int count = 0;
    int lost = 0;

    void Add(std::chrono::nanoseconds latency) {
        ++count;
        if (latency == kNever) ++lost;
        else worst = std::max(worst, latency);
    }

    std::string Text(const std::string & what) const {
        return std::to_string(count) + " " + what + " (worst " + Ms(worst) + ", " + std::to_string(lost) + " never)";
    }
};

/// A timer and the flag its callback sets, made and released together so
/// that a replacement allocates the same blocks in the same order.
struct TimerProbe {
    std::shared_ptr<std::atomic<bool>> fired;
    rclcpp::TimerBase::SharedPtr timer;

    explicit TimerProbe(const rclcpp::Node::SharedPtr & node)
    : fired(std::make_shared<std::atomic<bool>>(false)) {
        auto flag = fired;
        timer = node->create_wall_timer(5ms, [flag]() { flag->store(true); });
    }

    const void * handle() const { return timer->get_timer_handle().get(); }
    bool Fires() const { return WaitFor([this]() { return fired->load(); }, kTimerBound); }
};

/// Replaces a serviced timer with a new one until the new timer's rcl handle
/// lands at the destroyed one's address (no rebuild in between: destroying an
/// entity notifies nothing).
struct Replacements {
    int reused = 0;       // replacements at the destroyed timer's address
    int lost = 0;         // of those, never fired
    int fresh_lost = 0;   // timers at a fresh address that never fired
};

Replacements ReplaceAtTheSameAddress(const rclcpp::Node::SharedPtr & node, int wanted) {
    Replacements result;
    for (int attempt = 0; attempt < 300 && result.reused < wanted; ++attempt) {
        const void * old_handle = nullptr;
        {
            TimerProbe old(node);
            if (!old.Fires()) ++result.fresh_lost;
            old_handle = old.handle();
        }
        bool lost = false;
        {
            TimerProbe replacement(node);
            if (replacement.handle() == old_handle) {
                ++result.reused;
                lost = !replacement.Fires();
                if (lost) ++result.lost;
            } else if (!replacement.Fires()) {
                ++result.fresh_lost;
                lost = true;
            }
        }
        if (lost) {
            // A rebuild without the lost timer, so the next attempt starts clean.
            auto flush = node->create_subscription<std_msgs::msg::Empty>(
                "entity_wakeup_flush", 1, [](std_msgs::msg::Empty::ConstSharedPtr) {});
            std::this_thread::sleep_for(20ms);
        }
    }
    return result;
}

class RclcppFixture : public ::testing::Test {
protected:
    void SetUp() override { iii_drone_test::IsolatedInit(); }
    void TearDown() override {
        if (rclcpp::ok()) rclcpp::shutdown();
    }
};

}  // namespace

// An idle node: every executor thread is blocked in its wait with no timeout,
// so only the creation's notify can wake it.
TEST_F(RclcppFixture, EntitiesCreatedOffThreadOnAnIdleNodeAreServiced) {
    for (const auto kind : WaitSetExecutors()) {
        SCOPED_TRACE(Name(kind));
        Harness harness(kind, "entity_wakeup_idle");
        harness.Spin();
        // Created while spinning; the node holds its groups weakly.
        auto group = harness.node()->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        std::this_thread::sleep_for(100ms);
        EXPECT_NE(harness.TimerLatency(), kNever) << "timer, default group";
        std::this_thread::sleep_for(100ms);
        EXPECT_NE(harness.TimerLatency(group), kNever) << "timer, group made while spinning";
        std::this_thread::sleep_for(100ms);
        EXPECT_NE(harness.SubscriptionLatency(), kNever) << "subscription";
        std::this_thread::sleep_for(100ms);
        EXPECT_NE(harness.ServiceLatency(group), kNever) << "service";
    }
}

// Every executor thread is busy in a callback when the entity is created, so
// no thread is waiting: the notify must still reach the next wait.
TEST_F(RclcppFixture, EntitiesCreatedWhileEveryThreadIsBusyAreServiced) {
    for (const auto kind : AllExecutors()) {
        SCOPED_TRACE(Name(kind));
        // Declared before the harness: its executor threads end after a release.
        std::mutex mutex;
        std::condition_variable released_cv;
        bool released = false;
        std::atomic<size_t> blocked{0};
        auto release = [&]() {
            {
                std::lock_guard<std::mutex> lock(mutex);
                released = true;
            }
            released_cv.notify_all();
        };
        Harness harness(kind, "entity_wakeup_busy");
        struct ReleaseOnExit {
            std::function<void()> release;
            ~ReleaseOnExit() { release(); }
        } release_on_exit{release};
        const size_t threads = Threads(kind);

        // One blocking callback per executor thread, each in a group of its own.
        std::vector<rclcpp::CallbackGroup::SharedPtr> groups;
        std::vector<rclcpp::TimerBase::SharedPtr> blockers;
        for (size_t i = 0; i < threads; ++i) {
            groups.push_back(harness.node()->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
            auto timer = std::make_shared<rclcpp::TimerBase::SharedPtr>();
            *timer = harness.node()->create_wall_timer(1ms, [&, timer]() {
                (*timer)->cancel();
                ++blocked;
                std::unique_lock<std::mutex> lock(mutex);
                released_cv.wait(lock, [&]() { return released; });
            }, groups.back());
            blockers.push_back(*timer);
        }
        harness.Spin();
        ASSERT_TRUE(WaitFor([&]() { return blocked.load() == threads; }, 2s))
            << "blockers did not start: " << blocked.load() << " of " << threads;

        auto fired = std::make_shared<std::atomic<bool>>(false);
        auto timer = harness.node()->create_wall_timer(5ms, [fired]() { fired->store(true); });
        std::this_thread::sleep_for(50ms);
        release();
        EXPECT_TRUE(WaitFor([&]() { return fired->load(); }, kTimerBound))
            << "a timer created while every thread was busy never fired";
        harness.Stop();
        for (auto & blocker : blockers) blocker->cancel();
    }
}

// A busy node (a 1 kHz timer and a 1 kHz subscription in groups of their
// own) wakes its wait about 2000 times a second, so creations and
// destructions race the waits' returns.
TEST_F(RclcppFixture, EntitiesCreatedOffThreadBesideTrafficAreServiced) {
    const int trials = Trials();
    for (const auto kind : WaitSetExecutors()) {
        SCOPED_TRACE(Name(kind));
        Harness harness(kind, "entity_wakeup_traffic");
        auto traffic_group = harness.node()->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        std::atomic<int> ticks{0};
        auto traffic_timer = harness.node()->create_wall_timer(1ms, [&]() { ++ticks; }, traffic_group);
        rclcpp::SubscriptionOptions traffic_options;
        traffic_options.callback_group =
            harness.node()->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        std::atomic<int> messages{0};
        auto traffic_subscription = harness.node()->create_subscription<std_msgs::msg::Empty>(
            "entity_wakeup_traffic_stream", rclcpp::QoS(10),
            [&](std_msgs::msg::Empty::ConstSharedPtr) { ++messages; }, traffic_options);
        auto traffic_node = std::make_shared<rclcpp::Node>("entity_wakeup_traffic_source");
        auto traffic_publisher =
            traffic_node->create_publisher<std_msgs::msg::Empty>("entity_wakeup_traffic_stream", rclcpp::QoS(10));
        std::atomic<bool> publishing{true};
        std::thread source([&]() {
            while (publishing) {
                traffic_publisher->publish(std_msgs::msg::Empty());
                std::this_thread::sleep_for(1ms);
            }
        });
        struct StopSource {
            std::atomic<bool> & publishing;
            std::thread & source;
            ~StopSource() {
                publishing = false;
                if (source.joinable()) source.join();
            }
        } stop_source{publishing, source};
        // Stops the executor before the locals its callbacks use go.
        struct StopHarness {
            Harness & harness;
            ~StopHarness() { harness.Stop(); }
        } stop_harness{harness};

        harness.Spin();
        auto group = harness.node()->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        ASSERT_TRUE(WaitFor([&]() { return messages.load() > 10; }, kDiscoveryBound)) << "no traffic";

        Tally timers, subscriptions, services;
        for (int trial = 0; trial < trials; ++trial) {
            timers.Add(harness.TimerLatency(trial % 2 == 0 ? nullptr : group));
            // Discovery makes these slower: a quarter as many.
            if (trial % 4 != 0) continue;
            subscriptions.Add(harness.SubscriptionLatency(trial % 8 == 0 ? nullptr : group));
            services.Add(harness.ServiceLatency(trial % 8 == 0 ? nullptr : group));
        }
        std::cout << "[entity wake-up] " << Name(kind) << ": " << timers.Text("timers") << ", "
                  << subscriptions.Text("subscriptions") << ", " << services.Text("services") << std::endl;
        EXPECT_EQ(timers.lost, 0);
        EXPECT_EQ(subscriptions.lost, 0);
        EXPECT_EQ(services.lost, 0);
        EXPECT_GT(ticks.load(), 0);
    }
}

// The ingress pattern (awareness handler, mission executor, Custom Operation,
// overview providers): a callback group kept off the node's executor and spun
// by a SingleThreadedExecutor of its own, while the node spins in III's
// executor. Entities are made in and removed from that group from a third
// thread.
TEST_F(RclcppFixture, EntitiesInAnIngressGroupCreatedOffThreadAreServiced) {
    auto node = std::make_shared<rclcpp::Node>("entity_wakeup_ingress");
    auto ingress_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    auto node_executor = std::make_shared<iii_drone::utils::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
    node_executor->add_node(node);
    auto ingress_executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    ingress_executor->add_callback_group(ingress_group, node->get_node_base_interface());
    auto source = std::make_shared<rclcpp::Node>("entity_wakeup_ingress_source");
    Spinner node_spinner(node_executor);
    Spinner ingress_spinner(ingress_executor);
    node_spinner.Start();
    ingress_spinner.Start();
    std::this_thread::sleep_for(200ms);

    Tally timers, subscriptions;
    for (int trial = 0; trial < Trials(); ++trial) {
        auto fired = std::make_shared<std::atomic<bool>>(false);
        const auto created = std::chrono::steady_clock::now();
        auto timer = node->create_wall_timer(5ms, [fired]() { fired->store(true); }, ingress_group);
        timers.Add(WaitFor([&]() { return fired->load(); }, kTimerBound)
            ? std::chrono::steady_clock::now() - created : kNever);
        timer.reset();
        if (trial % 4 != 0) continue;

        const std::string topic = "entity_wakeup_ingress_" + std::to_string(trial);
        auto publisher = source->create_publisher<std_msgs::msg::Empty>(topic, rclcpp::QoS(10).reliable());
        auto received = std::make_shared<std::atomic<bool>>(false);
        rclcpp::SubscriptionOptions options;
        options.callback_group = ingress_group;
        const auto subscribed = std::chrono::steady_clock::now();
        auto subscription = node->create_subscription<std_msgs::msg::Empty>(
            topic, rclcpp::QoS(10).reliable(),
            [received](std_msgs::msg::Empty::ConstSharedPtr) { received->store(true); }, options);
        while (!received->load() && std::chrono::steady_clock::now() < subscribed + kDiscoveryBound) {
            publisher->publish(std_msgs::msg::Empty());
            std::this_thread::sleep_for(2ms);
        }
        subscriptions.Add(received->load() ? std::chrono::steady_clock::now() - subscribed : kNever);
    }
    std::cout << "[entity wake-up] ingress group: " << timers.Text("timers") << ", "
              << subscriptions.Text("subscriptions") << std::endl;
    EXPECT_EQ(timers.lost, 0);
    EXPECT_EQ(subscriptions.lost, 0);
    ingress_spinner.Stop();
    node_spinner.Stop();
    ingress_executor->remove_callback_group(ingress_group);
}

// An entity destroyed and another created at the same handle address before
// the executor rebuilds (a stop timer replaced from the BT thread, a
// subscription re-made). Wait-set executors drop destroyed entities before
// adding new ones, so the new one is serviced.
TEST_F(RclcppFixture, AnEntityReusingADestroyedEntitysAddressIsServiced) {
    for (const auto kind : WaitSetExecutors()) {
        SCOPED_TRACE(Name(kind));
        Harness harness(kind, "entity_wakeup_reuse");
        harness.Spin();
        const auto result = ReplaceAtTheSameAddress(harness.node(), 5);
        std::cout << "[entity wake-up] " << Name(kind) << ": " << result.reused
                  << " replacements at a destroyed timer's address, " << result.lost << " never fired" << std::endl;
        EXPECT_EQ(result.fresh_lost, 0) << "timers at a fresh address never fired";
        EXPECT_EQ(result.lost, 0);
    }
}

// rclcpp 28.1.x's EventsExecutor (the flight recorder): entities it gains
// while spinning, from another thread and never destroyed while it spins, as
// rosbag2's discovery thread subscribes to new topics, are serviced.
TEST_F(RclcppFixture, EventsExecutorServicesEntitiesAddedOffThreadAndKept) {
    Harness harness(ExecutorKind::Events, "entity_wakeup_events_kept");
    harness.Spin();
    std::vector<rclcpp::SubscriptionBase::SharedPtr> kept;
    std::vector<TimerProbe> timers;
    Tally subscriptions, timer_tally;
    for (int trial = 0; trial < Trials(); ++trial) {
        subscriptions.Add(harness.SubscriptionLatency(nullptr, &kept));
        if (trial % 4 == 0) {
            const auto created = std::chrono::steady_clock::now();
            timers.emplace_back(harness.node());
            timer_tally.Add(timers.back().Fires() ? std::chrono::steady_clock::now() - created : kNever);
            timers.back().timer->cancel();
        }
    }
    std::cout << "[entity wake-up] rclcpp EventsExecutor, kept entities: " << subscriptions.Text("subscriptions")
              << ", " << timer_tally.Text("timers") << std::endl;
    EXPECT_EQ(subscriptions.lost, 0);
    EXPECT_EQ(timer_tally.lost, 0);
    harness.Stop();
}

// The upstream defect the rule guards against (rclcpp 28.1.x): the
// EventsExecutor never services an entity created at the address of one
// destroyed since its last refresh. When this fails, rclcpp has fixed it:
// update docs/runtime-launch-and-node-graph.md section 5 and
// test/test_executor_rules.py.
TEST_F(RclcppFixture, EventsExecutorMissesAnEntityReusingADestroyedEntitysAddress) {
    Harness harness(ExecutorKind::Events, "entity_wakeup_events_reuse");
    harness.Spin();
    const auto result = ReplaceAtTheSameAddress(harness.node(), 3);
    std::cout << "[entity wake-up] rclcpp EventsExecutor: " << result.reused
              << " replacements at a destroyed timer's address, " << result.lost << " never fired" << std::endl;
    EXPECT_EQ(result.fresh_lost, 0) << "timers at a fresh address never fired";
    if (result.reused == 0) {
        GTEST_SKIP() << "the allocator never reused a destroyed timer's address";
    }
    EXPECT_EQ(result.lost, result.reused)
        << "the EventsExecutor now services a replaced entity: see the comment above";
    harness.Stop();
}
