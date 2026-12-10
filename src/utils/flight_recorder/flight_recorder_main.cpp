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
 */

#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <pthread.h>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/experimental/executors/events_executor/events_executor.hpp>
#include <rosbag2_transport/recorder.hpp>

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

    int status = 0;
    try {
        auto executor = std::make_shared<rclcpp::experimental::executors::EventsExecutor>();

        // Detached: it may still wait in sigwait() when the process ends
        // without a signal (a failed start).
        std::thread([executor, stop_signals]() {
            int signal_number = 0;
            sigwait(&stop_signals, &signal_number);
            executor->cancel();
        }).detach();

        auto recorder = std::make_shared<rosbag2_transport::Recorder>(rclcpp::NodeOptions());
        executor->add_node(recorder);
        executor->spin();

        recorder->stop();
        executor->remove_node(recorder);
    } catch (const std::exception & error) {
        std::fprintf(stderr, "flight_recorder: %s\n", error.what());
        status = 1;
    }

    rclcpp::shutdown();
    return status;
}
