/*
 * flight_recorder: the per-flight bag recorder of Supervision's flight data
 * (docs/flight-data.md "Recording").
 *
 * It is `ros2 bag record` with one change: rosbag2's recorder runs on rclcpp's
 * events executor instead of a SingleThreadedExecutor. With every topic
 * recorded (about 135 subscriptions, 1,300-1,450 messages/s in flight) the
 * single-threaded executor's wait over every subscription per message was
 * most of the recorder's CPU: on a replay of the 12-08 flight 14-36-17Z it
 * took 34 % of a core where the events executor takes about 10 %, for the
 * same messages (docs/pi-cpu-load-2026-12-09.md).
 *
 * The recording is rosbag2_transport::Recorder itself, configured by its node
 * parameters (record.*, storage.*) from a parameter file:
 *
 *   flight_recorder --ros-args --params-file <file>
 *
 * with the parameters under /rosbag2_recorder (the node's name). Constructing
 * the recorder starts the recording; it logs what `ros2 bag record` logs
 * ("Subscribed to topic '...'", which the daemon reads).
 *
 * SIGINT or SIGTERM stops the recording the way `ros2 bag record` does: the
 * executor stops, the recorder writes the rest of its cache and the bag's
 * metadata, and only then is ROS shut down.
 *
 * At the end of a recording it logs which topics lost samples in the
 * middleware, one line per topic, and the total in place of rosbag2's own
 * (transport_loss.hpp): best-effort losses at INFO, reliable ones at WARN.
 *
 * The bag carries every topic's message definition: where rosbag2's lookup
 * finds none (the action servers' _action/feedback and _action/status topics,
 * 22 per flight), DefinitionCompleter builds it from the installed interface
 * files (message_definitions.hpp), so the MCAP decodes without the packages.
 */

#include <chrono>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <exception>
#include <memory>
#include <pthread.h>
#include <thread>
#include <vector>

#include <rcl/event.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/experimental/executors/events_executor/events_executor.hpp>
#include <rcutils/logging.h>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_cpp/writers/sequential_writer.hpp>
#include <rosbag2_transport/config_options_from_node_params.hpp>
#include <rosbag2_transport/recorder.hpp>

#include "iii_drone_core/utils/flight_recorder/message_definitions.hpp"
#include "iii_drone_core/utils/flight_recorder/transport_loss.hpp"
#include "iii_drone_core/utils/executor_thread.hpp"

namespace {

/** rosbag2's sequential writer, with the definitions its own lookup leaves empty. */
class DefinitionCompletingWriter : public rosbag2_cpp::writers::SequentialWriter {
public:
    using rosbag2_cpp::writers::SequentialWriter::create_topic;

    void create_topic(const rosbag2_storage::TopicMetadata & topic) override {
        rosbag2_storage::MessageDefinition definition;
        try {
            definition = message_definitions_.get_full_text(topic.type);
        } catch (const std::exception &) {  // silent: the completer below supplies it
            definition.topic_type = topic.type;
            definition.encoding = "unknown";
        }
        if (definition.encoding == "unknown" || definition.encoded_message_definition.empty()) {
            if (const auto text = completer_.Definition(topic.type)) {
                definition.topic_type = topic.type;
                definition.encoding = "ros2msg";
                definition.encoded_message_definition = *text;
            }
        }
        rosbag2_cpp::writers::SequentialWriter::create_topic(topic, definition);
    }

private:
    iii_drone::utils::flight_recorder::DefinitionCompleter completer_{
        iii_drone::utils::flight_recorder::AmentInterfaceFileReader()};
};

using iii_drone::utils::flight_recorder::IsRosbag2TransportLossTotal;
using iii_drone::utils::flight_recorder::LossLogLevel;
using iii_drone::utils::flight_recorder::TransportLossTracker;
using iii_drone::utils::flight_recorder::TransportLossReport;

rcutils_logging_output_handler_t g_output_handler = nullptr;

/** The installed output handler, without rosbag2's total (the report replaces it). */
void OutputHandlerWithoutRosbag2LossTotal(
    const rcutils_log_location_t * location, int severity, const char * name,
    rcutils_time_point_value_t timestamp, const char * format, va_list * args)
{
    if (IsRosbag2TransportLossTotal(name, severity, format)) {
        return;  // silent: TransportLossReport logs the total with the topics
    }
    if (g_output_handler != nullptr) {
        g_output_handler(location, severity, name, timestamp, format, args);
    }
}

/** Reads every recorded topic's publisher count and cumulative message-lost
 *  count from the middleware into the tracker. The subscriptions are found
 *  through the node's callback groups (locked), not the recorder's own map,
 *  which its discovery thread writes. */
void ObserveTransportLosses(rclcpp::Node & node, TransportLossTracker & tracker)
{
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
    node.get_node_base_interface()->for_each_callback_group([&subscriptions](rclcpp::CallbackGroup::SharedPtr group) {
        group->collect_all_ptrs(
            [&subscriptions](const rclcpp::SubscriptionBase::SharedPtr & subscription) {
                subscriptions.push_back(subscription);
            },
            [](const rclcpp::ServiceBase::SharedPtr &) {}, [](const rclcpp::ClientBase::SharedPtr &) {},
            [](const rclcpp::TimerBase::SharedPtr &) {}, [](const rclcpp::Waitable::SharedPtr &) {});
    });
    const double now_s = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    for (const auto & subscription : subscriptions) {
        const auto & handlers = subscription->get_event_handlers();
        const auto handler = handlers.find(RCL_SUBSCRIPTION_MESSAGE_LOST);
        if (handler == handlers.end()) {
            continue;  // silent: a middleware without message-lost events reports none
        }
        const auto data = handler->second->take_data();
        if (!data) {
            continue;  // silent: rclcpp logged why the event could not be taken
        }
        const std::string topic = subscription->get_topic_name();
        // The QoS is read once, at the topic's first reading (the tracker keeps it).
        const bool reliable = tracker.IsNew(topic) &&
            subscription->get_actual_qos().reliability() == rclcpp::ReliabilityPolicy::Reliable;
        const auto status = std::static_pointer_cast<rclcpp::QOSMessageLostInfo>(data);
        tracker.Observe(topic, reliable, subscription->get_publisher_count(), status->total_count, now_s);
    }
}

}  // namespace

int main(int argc, char ** argv)
{
    // Every thread started from here on inherits the blocked signals; only
    // the waiter below takes them, so no handler runs inside rosbag2 or DDS.
    sigset_t stop_signals;
    sigemptyset(&stop_signals);
    sigaddset(&stop_signals, SIGINT);
    sigaddset(&stop_signals, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);

    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    g_output_handler = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(OutputHandlerWithoutRosbag2LossTotal);

    int status = 0;
    try {
        // rclcpp 28.1.x's events executor never services an entity created
        // at the address of one destroyed since its last refresh. The
        // recorder only adds subscriptions while it spins (rosbag2's
        // discovery thread) and destroys none until it stops, so it is not
        // exposed (docs/runtime-launch-and-node-graph.md section 5,
        // test/test_executor_rules.py).
        auto executor = std::make_shared<rclcpp::experimental::executors::EventsExecutor>();

        // Detached: it may still wait in sigwait() when the process ends
        // without a signal (a failed start). A stop signal during the
        // recorder's setup below comes before spin(), and rclcpp loses a
        // cancel() made before spin() (N94): the cancel is re-sent until
        // spin() has returned, so the bag is closed instead of the recorder
        // running on until Supervision kills it.
        auto spin_ended = std::make_shared<iii_drone::utils::ExecutorSpinSignal>();
        std::thread([executor, stop_signals, spin_ended]() {
            int signal_number = 0;
            sigwait(&stop_signals, &signal_number);
            iii_drone::utils::CancelUntilSpinEnds(
                *executor, *spin_ended, rclcpp::get_logger("rosbag2_recorder"), "flight_recorder", "recorder");
        }).detach();

        // The recording's options from the node parameters (record.*, storage.*),
        // read the way the recorder's own parameter constructor reads them.
        rosbag2_storage::StorageOptions storage_options;
        rosbag2_transport::RecordOptions record_options;
        {
            auto parameters = std::make_shared<rclcpp::Node>("rosbag2_recorder", rclcpp::NodeOptions());
            storage_options = rosbag2_transport::get_storage_options_from_node_params(*parameters);
            record_options = rosbag2_transport::get_record_options_from_node_params(*parameters);
        }
        auto writer = std::make_shared<rosbag2_cpp::Writer>(std::make_unique<DefinitionCompletingWriter>());
        auto recorder = std::make_shared<rosbag2_transport::Recorder>(
            writer, storage_options, record_options, "rosbag2_recorder", rclcpp::NodeOptions());
        recorder->record();
        // About once a second: which topic lost samples, and whether at a
        // publisher match (transport_loss.hpp).
        TransportLossTracker losses;
        auto loss_timer = recorder->create_wall_timer(
            std::chrono::seconds(1), [&recorder, &losses]() { ObserveTransportLosses(*recorder, losses); });
        executor->add_node(recorder);
        executor->spin();
        spin_ended->MarkSpinEnded();

        loss_timer->cancel();
        ObserveTransportLosses(*recorder, losses);
        recorder->stop();
        for (const auto & line : TransportLossReport(losses.Losses())) {
            if (line.level == LossLogLevel::kWarn) {
                RCLCPP_WARN(recorder->get_logger(), "%s", line.text.c_str());
            } else {
                RCLCPP_INFO(recorder->get_logger(), "%s", line.text.c_str());
            }
        }
        executor->remove_node(recorder);
    } catch (const std::exception & error) {
        std::fprintf(stderr, "flight_recorder: %s\n", error.what());
        status = 1;
    }

    rclcpp::shutdown();
    return status;
}
