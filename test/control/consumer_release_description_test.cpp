#include <gtest/gtest.h>

#include <string>

#include <iii_drone_core/control/maneuver/consumer_release_description.hpp>

using iii_drone::control::maneuver::DescribeConsumerRelease;
using iii_drone::control::maneuver::Px4NavStateLabel;
using Request = iii_drone_interfaces::srv::ReleaseConsumerControl::Request;

// Only an operator mode change, a stick override, a failsafe or a cable latch
// loss is a Mission Exit (proof soak 2026-12-12: a Custom Operation ended by
// the operator's Hold was logged as a Mission Exit).
TEST(ConsumerReleaseDescription, OnlyAMissionExitIsNamedMissionExit) {
    EXPECT_STREQ(DescribeConsumerRelease(Request::REASON_OPERATOR_MODE_CHANGE).kind, "Mission Exit");
    EXPECT_STREQ(DescribeConsumerRelease(Request::REASON_OPERATOR_MODE_CHANGE).cause,
        "operator mode change");
    EXPECT_STREQ(DescribeConsumerRelease(Request::REASON_OPERATOR_STICK_OVERRIDE).kind, "Mission Exit");
    EXPECT_STREQ(DescribeConsumerRelease(Request::REASON_FAILSAFE).kind, "Mission Exit");
    EXPECT_STREQ(DescribeConsumerRelease(Request::REASON_CABLE_LATCH_LOST).kind, "Mission Exit");
    EXPECT_STREQ(DescribeConsumerRelease(Request::REASON_CABLE_LATCH_LOST).cause,
        "cable latch lost during the landing on the cable");

    EXPECT_STREQ(DescribeConsumerRelease(Request::REASON_FRESH_RUN).kind, "New run");
    EXPECT_STREQ(DescribeConsumerRelease(Request::REASON_MODE_DEACTIVATED).kind, "Mode deactivated");
    EXPECT_STREQ(DescribeConsumerRelease(Request::REASON_MODE_DEACTIVATED).cause,
        "PX4 left the consumer's mode");
    EXPECT_STREQ(DescribeConsumerRelease(Request::REASON_PX4_HANDOFF).kind, "Handoff to PX4");
    EXPECT_STREQ(DescribeConsumerRelease(Request::REASON_OTHER).kind, "Consumer release");
    EXPECT_STREQ(DescribeConsumerRelease(200).kind, "Consumer release");
}

TEST(ConsumerReleaseDescription, NavStateLabelNamesTheModeAndNeverInventsManual) {
    EXPECT_EQ(Px4NavStateLabel(Request::NAV_STATE_UNKNOWN), "unknown");
    EXPECT_EQ(Px4NavStateLabel(0), "0 = Manual");
    EXPECT_EQ(Px4NavStateLabel(2), "2 = Position");
    EXPECT_EQ(Px4NavStateLabel(4), "4 = Hold");
    EXPECT_EQ(Px4NavStateLabel(18), "18 = Land");
    // External modes: the proof soak's Custom Operation (28) and mission (23).
    EXPECT_EQ(Px4NavStateLabel(23), "23 = external mode 1");
    EXPECT_EQ(Px4NavStateLabel(28), "28 = external mode 6");
    EXPECT_EQ(Px4NavStateLabel(30), "30 = external mode 8");
    EXPECT_EQ(Px4NavStateLabel(31), "31");
    // No parentheses: log parsers read "Mission Exit (...)" up to the first ')'.
    for (unsigned state = 0; state < 256; ++state) {
        EXPECT_EQ(Px4NavStateLabel(static_cast<uint8_t>(state)).find_first_of("()"),
            std::string::npos) << state;
    }
}
