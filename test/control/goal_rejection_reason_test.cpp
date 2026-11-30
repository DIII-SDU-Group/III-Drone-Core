#include <gtest/gtest.h>

#include <iii_drone_core/control/maneuver/goal_rejection_reason.hpp>

using namespace iii_drone::control::maneuver;

TEST(GoalRejectionReason, KeepsTheFirstReasonUntilTaken) {
    TakeGoalRejectionReason();
    EXPECT_EQ(TakeGoalRejectionReason(), "");

    NoteGoalRejectionReason("the target is %.2f m above the ground, below the minimum of %.2f m", 0.136, 0.25);
    NoteGoalRejectionReason("a later check");
    EXPECT_EQ(TakeGoalRejectionReason(), "the target is 0.14 m above the ground, below the minimum of 0.25 m");
    EXPECT_EQ(TakeGoalRejectionReason(), "");
}
