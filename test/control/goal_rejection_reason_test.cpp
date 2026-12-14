#include <gtest/gtest.h>

#include <set>
#include <stdexcept>

#include <iii_drone_core/control/maneuver/goal_rejection_reason.hpp>

using namespace iii_drone::control::maneuver;

TEST(GoalRejectionReason, KeepsTheFirstReasonAndItsCodeUntilTaken) {
    (void)TakeGoalRejection();
    EXPECT_TRUE(TakeGoalRejection().empty());

    NoteGoalRejectionReason(ReasonCode::BELOW_MINIMUM_ALTITUDE,
        "the target is %.2f m above the ground, below the minimum of %.2f m", 0.136, 0.25);
    NoteGoalRejectionReason(ReasonCode::NOT_IN_CONTROL, "a later check");
    const ReasonNote note = TakeGoalRejection();
    EXPECT_EQ(note.code, ReasonCode::BELOW_MINIMUM_ALTITUDE);
    EXPECT_EQ(note.reason, "the target is 0.14 m above the ground, below the minimum of 0.25 m");
    EXPECT_TRUE(TakeGoalRejection().empty());

    // A message without arguments is taken as is (no format expansion).
    NoteGoalRejectionReason(ReasonCode::INVALID_PARAMETERS, "100% invalid");
    EXPECT_EQ(TakeGoalRejectionReason(), "100% invalid");
}

// The codes are the interface's constants: stable names, each its own value,
// version 1. A code is never renamed or reused (ManeuverReasonCode.msg).
TEST(GoalRejectionReason, TheCodesAreTheInterfaceConstantsAndEachIsItsOwnName) {
    EXPECT_EQ(ReasonCode::VERSION, 1);
    EXPECT_EQ(ReasonCode::NONE, "");
    const auto & codes = KnownReasonCodes();
    EXPECT_EQ(codes.size(), 26U);
    std::set<std::string> unique(codes.begin(), codes.end());
    EXPECT_EQ(unique.size(), codes.size());
    for (const auto & code : codes) {
        EXPECT_FALSE(code.empty());
        for (const char c : code) {
            EXPECT_TRUE((c >= 'A' && c <= 'Z') || c == '_') << code;
        }
    }
    // The codes the clients decide on (the harness's straight fallback, the
    // deploy workflow's retry rule) keep their exact values.
    EXPECT_EQ(ReasonCode::TARGET_TOO_CLOSE_TO_CONDUCTOR, "TARGET_TOO_CLOSE_TO_CONDUCTOR");
    EXPECT_EQ(ReasonCode::NO_POWERLINE_OVERVIEW, "NO_POWERLINE_OVERVIEW");
    EXPECT_EQ(ReasonCode::STRAIGHT_PATH_CONDUCTOR_GUARD, "STRAIGHT_PATH_CONDUCTOR_GUARD");
    EXPECT_EQ(ReasonCode::BELOW_MINIMUM_ALTITUDE, "BELOW_MINIMUM_ALTITUDE");
    EXPECT_EQ(ReasonCode::PLANNING_TIME_LIMIT, "PLANNING_TIME_LIMIT");
    EXPECT_EQ(ReasonCode::PLANNER_NO_PATH, "PLANNER_NO_PATH");
    EXPECT_EQ(ReasonCode::TRANSIT_FOLLOWING_ERROR, "TRANSIT_FOLLOWING_ERROR");
    EXPECT_EQ(ReasonCode::TERMINAL_CLEARANCE_EXHAUSTED, "TERMINAL_CLEARANCE_EXHAUSTED");
    EXPECT_EQ(ReasonCode::CONTINUITY_REJECT, "CONTINUITY_REJECT");
    EXPECT_EQ(ReasonCode::REFERENCE_LOSS, "REFERENCE_LOSS");
    EXPECT_EQ(ReasonCode::INVALID_PARAMETERS, "INVALID_PARAMETERS");
    EXPECT_EQ(ReasonCode::MANEUVER_BUSY, "MANEUVER_BUSY");
    EXPECT_EQ(ReasonCode::CONSUMER_RELEASED, "CONSUMER_RELEASED");
    EXPECT_EQ(ReasonCode::CANCELLED, "CANCELLED");
}

TEST(GoalRejectionReason, ACodedFailureKeepsItsCodeThroughTheException) {
    try {
        throw CodedFailure(ReasonCode::PLANNER_NO_PATH, "A* failed to find a cable-safe path");
    } catch (const std::runtime_error & error) {
        const auto * coded = dynamic_cast<const CodedFailure *>(&error);
        ASSERT_NE(coded, nullptr);
        EXPECT_EQ(coded->code(), ReasonCode::PLANNER_NO_PATH);
        EXPECT_STREQ(error.what(), "A* failed to find a cable-safe path");
    }
}

namespace {
TerminalOutcome failed(const std::string & terminal_reason) {
    TerminalOutcome outcome;
    outcome.terminal_reason = terminal_reason;
    outcome.action_name = "fly_to_position";
    outcome.consumer_kind = "Mission Exit";
    return outcome;
}
}  // namespace

// The worker's terminal reason and its notes map to the result's code.
TEST(GoalRejectionReason, TerminalReasonNoteMapsEveryEnding) {
    TerminalOutcome success = failed("MANEUVER_HAS_SUCCEEDED");
    success.success = true;
    EXPECT_TRUE(TerminalReasonNote(success).empty());

    auto released = failed("CONSUMER_RELEASED");
    released.canceling = true;  // a release decides even when the client also canceled
    EXPECT_EQ(TerminalReasonNote(released).code, ReasonCode::CONSUMER_RELEASED);
    EXPECT_EQ(TerminalReasonNote(released).reason, "consumer released (Mission Exit)");

    auto canceled = failed("ACTION_CANCEL_REQUEST");
    canceled.canceling = true;
    canceled.noted_failure = {ReasonCode::VEHICLE_NOT_READY, "a note does not override a cancel"};
    EXPECT_EQ(TerminalReasonNote(canceled).code, ReasonCode::CANCELLED);

    auto following = failed("TRANSIT_FOLLOWING_ERROR");
    following.following_error = "fly_to_position (request r) stopped following its reference";
    EXPECT_EQ(TerminalReasonNote(following).code, ReasonCode::TRANSIT_FOLLOWING_ERROR);
    EXPECT_EQ(TerminalReasonNote(following).reason, following.following_error);

    auto continuity = failed("REFERENCE_LOSS_ABORT");
    continuity.reference_fault = {ReasonCode::CONTINUITY_REJECT, "reference violates continuity envelope"};
    EXPECT_EQ(TerminalReasonNote(continuity).code, ReasonCode::CONTINUITY_REJECT);
    EXPECT_NE(TerminalReasonNote(continuity).reason.find("reference violates continuity envelope"), std::string::npos);
    // An older consumer that names no fault: a reference loss.
    EXPECT_EQ(TerminalReasonNote(failed("REFERENCE_LOSS_ABORT")).code, ReasonCode::REFERENCE_LOSS);

    auto planner = failed("MANEUVER_HAS_FAILED");
    planner.noted_failure = {ReasonCode::PLANNING_TIME_LIMIT, "planning exceeded its 5 s time limit"};
    EXPECT_EQ(TerminalReasonNote(planner).code, ReasonCode::PLANNING_TIME_LIMIT);
    EXPECT_EQ(TerminalReasonNote(planner).reason, "planning exceeded its 5 s time limit");

    auto native = failed("MANEUVER_HAS_FAILED");
    native.operator_native_control = true;
    EXPECT_EQ(TerminalReasonNote(native).code, ReasonCode::NOT_IN_CONTROL);

    EXPECT_EQ(TerminalReasonNote(failed("MANEUVER_HAS_FAILED")).code, ReasonCode::MANEUVER_FAILED);
    EXPECT_EQ(TerminalReasonNote(failed("CONTROLLED_ACTION_CANCEL_PROOF_FAILED")).code, ReasonCode::MANEUVER_FAILED);
    EXPECT_NE(TerminalReasonNote(failed("UNKNOWN")).reason.find("UNKNOWN"), std::string::npos);
}
