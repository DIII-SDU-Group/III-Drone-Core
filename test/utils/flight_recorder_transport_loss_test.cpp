#include <gtest/gtest.h>

#include <string>
#include <vector>

#include <rcutils/logging.h>

#include "iii_drone_core/utils/flight_recorder/transport_loss.hpp"

using iii_drone::utils::flight_recorder::IsRosbag2TransportLossTotal;
using iii_drone::utils::flight_recorder::LossLogLevel;
using iii_drone::utils::flight_recorder::LossLogLine;
using iii_drone::utils::flight_recorder::TopicTransportLoss;
using iii_drone::utils::flight_recorder::TransportLossReport;
using iii_drone::utils::flight_recorder::TransportLossTracker;

namespace {

TopicTransportLoss Find(const std::vector<TopicTransportLoss> & losses, const std::string & topic) {
    for (const auto & loss : losses) {
        if (loss.topic == topic) {
            return loss;
        }
    }
    ADD_FAILURE() << "no loss for " << topic;
    return {};
}

}  // namespace

// S002 (soak-1 cycle 8, N70): one sample lost on a reliable subscription within
// 5 ms of its creation, the publisher's history handshake at the match. It is
// reported per topic at INFO and kept out of the total.
TEST(FlightRecorderTransportLoss, AReliableLossAtTheMatchIsTheHandshake) {
    TransportLossTracker tracker(5.0);
    tracker.Observe("/mission/modes/cable_charging/status", true, 1, 1, 100.0);
    tracker.Observe("/clock", true, 1, 0, 100.0);
    tracker.Observe("/clock", true, 1, 1, 104.0);
    const auto losses = tracker.Losses();
    ASSERT_EQ(losses.size(), 2u);
    EXPECT_EQ(Find(losses, "/mission/modes/cable_charging/status").lost_at_match, 1u);
    EXPECT_EQ(Find(losses, "/mission/modes/cable_charging/status").lost, 0u);
    EXPECT_EQ(Find(losses, "/clock").lost_at_match, 1u);

    const auto lines = TransportLossReport(losses);
    ASSERT_EQ(lines.size(), 3u);
    for (const auto & line : lines) {
        EXPECT_EQ(line.level, LossLogLevel::kInfo) << line.text;
    }
    EXPECT_EQ(lines.back().text,
              "Number of messages lost on the transport layer: 0 (reliable topics 0, best-effort topics 0; "
              "not counted: 2 published before a publisher match)");
}

TEST(FlightRecorderTransportLoss, AReliableLossAfterTheHandshakeIsARecordingGap) {
    TransportLossTracker tracker(5.0);
    tracker.Observe("/tf", true, 1, 0, 100.0);
    tracker.Observe("/tf", true, 1, 3, 130.0);
    const auto losses = tracker.Losses();
    ASSERT_EQ(losses.size(), 1u);
    EXPECT_EQ(losses[0].lost, 3u);
    EXPECT_EQ(losses[0].lost_at_match, 0u);

    const auto lines = TransportLossReport(losses);
    ASSERT_EQ(lines.size(), 2u);
    EXPECT_EQ(lines[0].level, LossLogLevel::kWarn);
    EXPECT_NE(lines[0].text.find("'/tf' (reliable): 3 while recording"), std::string::npos) << lines[0].text;
    EXPECT_EQ(lines[1].level, LossLogLevel::kWarn);
    EXPECT_EQ(lines[1].text.rfind("Number of messages lost on the transport layer: 3 (reliable topics 3", 0), 0u)
        << lines[1].text;
}

TEST(FlightRecorderTransportLoss, ANewPublisherOpensAHandshakeWindow) {
    TransportLossTracker tracker(5.0);
    tracker.Observe("/fmu/in/vehicle_command", true, 1, 0, 100.0);
    tracker.Observe("/fmu/in/vehicle_command", true, 2, 2, 200.0);  // a node restarted: a new publisher
    tracker.Observe("/fmu/in/vehicle_command", true, 2, 3, 203.0);  // still in its window
    tracker.Observe("/fmu/in/vehicle_command", true, 2, 4, 210.0);  // after it
    const auto loss = Find(tracker.Losses(), "/fmu/in/vehicle_command");
    EXPECT_EQ(loss.lost_at_match, 3u);
    EXPECT_EQ(loss.lost, 1u);
    // A publisher leaving opens no window.
    tracker.Observe("/fmu/in/vehicle_command", true, 1, 4, 211.0);
    tracker.Observe("/fmu/in/vehicle_command", true, 1, 5, 212.0);
    EXPECT_EQ(Find(tracker.Losses(), "/fmu/in/vehicle_command").lost, 2u);
}

TEST(FlightRecorderTransportLoss, BestEffortLossIsCountedAndInfo) {
    TransportLossTracker tracker(5.0);
    tracker.Observe("/fmu/out/vehicle_odometry", false, 1, 2, 100.0);  // at the match: still best effort
    tracker.Observe("/fmu/out/vehicle_odometry", false, 1, 5, 300.0);
    const auto losses = tracker.Losses();
    ASSERT_EQ(losses.size(), 1u);
    EXPECT_EQ(losses[0].lost, 5u);
    EXPECT_EQ(losses[0].lost_at_match, 0u);
    const auto lines = TransportLossReport(losses);
    ASSERT_EQ(lines.size(), 2u);
    EXPECT_EQ(lines[0].level, LossLogLevel::kInfo);
    EXPECT_NE(lines[0].text.find("'/fmu/out/vehicle_odometry' (best effort): 5"), std::string::npos);
    EXPECT_EQ(lines[1].level, LossLogLevel::kInfo);
    EXPECT_EQ(lines[1].text.rfind("Number of messages lost on the transport layer: 5 (", 0), 0u);
}

TEST(FlightRecorderTransportLoss, TheQosOfTheFirstReadingStands) {
    TransportLossTracker tracker(5.0);
    EXPECT_TRUE(tracker.IsNew("/clock"));
    tracker.Observe("/clock", true, 1, 0, 100.0);
    EXPECT_FALSE(tracker.IsNew("/clock"));
    tracker.Observe("/clock", false, 1, 1, 200.0);  // later readings do not read the QoS again
    EXPECT_TRUE(Find(tracker.Losses(), "/clock").reliable);
}

TEST(FlightRecorderTransportLoss, NothingLostIsNoReport) {
    TransportLossTracker tracker(5.0);
    tracker.Observe("/clock", true, 1, 0, 100.0);
    tracker.Observe("/clock", true, 1, 0, 200.0);
    EXPECT_TRUE(tracker.Losses().empty());
    EXPECT_TRUE(TransportLossReport({}).empty());
}

TEST(FlightRecorderTransportLoss, GapsComeFirst) {
    const auto lines = TransportLossReport({
        {"/a", false, 9, 0},
        {"/b", true, 0, 4},
        {"/c", true, 1, 0},
    });
    ASSERT_EQ(lines.size(), 4u);
    EXPECT_NE(lines[0].text.find("'/c'"), std::string::npos);
    EXPECT_NE(lines[1].text.find("'/a'"), std::string::npos);
    EXPECT_NE(lines[2].text.find("'/b'"), std::string::npos);
    EXPECT_EQ(lines[3].text,
              "Number of messages lost on the transport layer: 10 (reliable topics 1, best-effort topics 9; "
              "not counted: 4 published before a publisher match)");
    EXPECT_EQ(lines[3].level, LossLogLevel::kWarn);
}

TEST(FlightRecorderTransportLoss, OnlyRosbag2sOwnTotalIsReplaced) {
    const char * format = "Number of messages lost on the transport layer: %lu";
    EXPECT_TRUE(IsRosbag2TransportLossTotal("rosbag2_recorder", RCUTILS_LOG_SEVERITY_WARN, format));
    EXPECT_FALSE(IsRosbag2TransportLossTotal("rosbag2_recorder", RCUTILS_LOG_SEVERITY_INFO, format));
    EXPECT_FALSE(IsRosbag2TransportLossTotal("other_node", RCUTILS_LOG_SEVERITY_WARN, format));
    EXPECT_FALSE(IsRosbag2TransportLossTotal("rosbag2_recorder", RCUTILS_LOG_SEVERITY_WARN, "%s"));
    EXPECT_FALSE(IsRosbag2TransportLossTotal(nullptr, RCUTILS_LOG_SEVERITY_WARN, format));
    EXPECT_FALSE(IsRosbag2TransportLossTotal("rosbag2_recorder", RCUTILS_LOG_SEVERITY_WARN, nullptr));
}
