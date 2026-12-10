#include <gtest/gtest.h>

#include <map>
#include <string>

#include "iii_drone_core/utils/flight_recorder/message_definitions.hpp"

using iii_drone::utils::flight_recorder::AmentInterfaceFileReader;
using iii_drone::utils::flight_recorder::DefinitionCompleter;
using iii_drone::utils::flight_recorder::QualifiedFieldType;

namespace {

DefinitionCompleter fakeCompleter(std::map<std::string, std::string> files) {
    return DefinitionCompleter([files](const std::string & package, const std::string & path)
                                   -> std::optional<std::string> {
        const auto found = files.find(package + "/" + path);
        if (found == files.end()) {
            return std::nullopt;
        }
        return found->second;
    });
}

const std::string kSeparator(80, '=');

}  // namespace

TEST(FlightRecorderDefinitions, FieldTypesArePackageQualified) {
    EXPECT_EQ(QualifiedFieldType("GoalStatus[]", "action_msgs"), "action_msgs/GoalStatus");
    EXPECT_EQ(QualifiedFieldType("geometry_msgs/msg/Point[3]", "x"), "geometry_msgs/Point");
    EXPECT_EQ(QualifiedFieldType("string<=8", "x"), "");
    EXPECT_EQ(QualifiedFieldType("float64[]", "x"), "");
    EXPECT_EQ(QualifiedFieldType("Header", "x"), "std_msgs/Header");
}

TEST(FlightRecorderDefinitions, AnArrayOfARelativeTypeIsResolved) {
    auto completer = fakeCompleter({
        {"action_msgs/msg/GoalStatusArray.msg", "# An array of goal statuses.\nGoalStatus[] status_list\n"},
        {"action_msgs/msg/GoalStatus.msg", "int8 STATUS_UNKNOWN = 0\nGoalInfo goal_info\nint8 status\n"},
        {"action_msgs/msg/GoalInfo.msg", "unique_identifier_msgs/UUID goal_id\nbuiltin_interfaces/Time stamp\n"},
        {"unique_identifier_msgs/msg/UUID.msg", "uint8[16] uuid\n"},
        {"builtin_interfaces/msg/Time.msg", "int32 sec\nuint32 nanosec\n"},
    });
    const auto definition = completer.Definition("action_msgs/msg/GoalStatusArray");
    ASSERT_TRUE(definition.has_value());
    EXPECT_EQ(*definition,
        "# An array of goal statuses.\naction_msgs/GoalStatus[] status_list\n"
        + kSeparator + "\nMSG: action_msgs/GoalStatus\n"
        "int8 STATUS_UNKNOWN = 0\naction_msgs/GoalInfo goal_info\nint8 status\n"
        + kSeparator + "\nMSG: action_msgs/GoalInfo\n"
        "unique_identifier_msgs/UUID goal_id\nbuiltin_interfaces/Time stamp\n"
        + kSeparator + "\nMSG: unique_identifier_msgs/UUID\nuint8[16] uuid\n"
        + kSeparator + "\nMSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n");
}

TEST(FlightRecorderDefinitions, AnActionFeedbackMessageIsBuiltFromItsActionFile) {
    auto completer = fakeCompleter({
        {"iii_drone_interfaces/action/Hover.action",
         "float64 duration\n---\nbool done\n---\n# progress\nTarget target\nfloat32 remaining_s\n"},
        {"iii_drone_interfaces/msg/Target.msg", "int32 id\n"},
        {"unique_identifier_msgs/msg/UUID.msg", "uint8[16] uuid\n"},
    });
    const auto definition = completer.Definition("iii_drone_interfaces/action/Hover_FeedbackMessage");
    ASSERT_TRUE(definition.has_value());
    EXPECT_EQ(*definition,
        "unique_identifier_msgs/UUID goal_id\niii_drone_interfaces/Hover_Feedback feedback\n"
        + kSeparator + "\nMSG: unique_identifier_msgs/UUID\nuint8[16] uuid\n"
        + kSeparator + "\nMSG: iii_drone_interfaces/Hover_Feedback\n"
        "# progress\niii_drone_interfaces/Target target\nfloat32 remaining_s\n"
        + kSeparator + "\nMSG: iii_drone_interfaces/Target\nint32 id\n");
    EXPECT_EQ(*completer.Definition("iii_drone_interfaces/action/Hover_Result"), "bool done\n");
}

TEST(FlightRecorderDefinitions, AMissingPartIsNoDefinition) {
    auto completer = fakeCompleter({{"a/msg/A.msg", "b/B inner\n"}});
    EXPECT_FALSE(completer.Definition("a/msg/A").has_value());
    EXPECT_FALSE(completer.Definition("a/msg/Missing").has_value());
}

TEST(FlightRecorderDefinitions, TheInstalledActionTypesOfTheRecordedTopicsResolve) {
    // The installed files: the two kinds rosbag2's own lookup left empty.
    DefinitionCompleter completer(AmentInterfaceFileReader());
    const auto status = completer.Definition("action_msgs/msg/GoalStatusArray");
    ASSERT_TRUE(status.has_value());
    EXPECT_NE(status->find("MSG: unique_identifier_msgs/UUID"), std::string::npos);
    const auto feedback = completer.Definition("iii_drone_interfaces/action/Hover_FeedbackMessage");
    ASSERT_TRUE(feedback.has_value());
    EXPECT_NE(feedback->find("MSG: iii_drone_interfaces/Hover_Feedback"), std::string::npos);
}
