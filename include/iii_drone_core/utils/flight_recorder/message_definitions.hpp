#pragma once

/*
 * The ros2msg definitions rosbag2's own lookup leaves empty.
 *
 * rosbag2 (Jazzy) stores no schema for the topics of every action server:
 * `<action>/_action/feedback` (`pkg/action/X_FeedbackMessage`, generated from
 * X.action, no .msg file of its own) and `<action>/_action/status`
 * (`action_msgs/msg/GoalStatusArray`, whose lookup fails although its files are
 * installed). The recorder warned "Message definition ... not found" for each,
 * 22 per flight, and the bag could not be decoded without the message packages.
 *
 * DefinitionCompleter builds the definition from the installed interface
 * files the way rosbag2 writes them (encoding "ros2msg"): the root type's text,
 * then each dependency once, after a line of 80 '=' and "MSG: pkg/Type".
 * Field types are written package-qualified so that a decoder resolves every
 * one without the packages installed.
 */

#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace iii_drone::utils::flight_recorder {

/** Reads an installed interface file: (package, relative path) -> text, or nullopt. */
using InterfaceFileReader =
    std::function<std::optional<std::string>(const std::string & package, const std::string & relative_path)>;

/** The file reader over the ament index (share/<package>/<relative_path>). */
InterfaceFileReader AmentInterfaceFileReader();

class DefinitionCompleter {
public:
    explicit DefinitionCompleter(InterfaceFileReader reader);

    /** The ros2msg definition of `type` ("pkg/msg/Name", "pkg/action/Name_Feedback",
     *  "pkg/action/Name_FeedbackMessage", "pkg/Name"), or nullopt when a part of it
     *  cannot be found. */
    std::optional<std::string> Definition(const std::string & type);

private:
    struct Resolved {
        std::string package;
        std::string name;  // "Hover_Feedback", "GoalStatus"
        std::string text;  // fields with package-qualified types
        std::vector<std::string> dependencies;  // "pkg/Name"
    };

    std::optional<Resolved> resolve(const std::string & type);
    std::optional<std::string> actionSection(const std::string & package, const std::string & name);

    InterfaceFileReader reader_;
};

/** "pkg/Type" for a field type written in a definition of `package` ("Point" ->
 *  "pkg/Point", "geometry_msgs/msg/Point" -> "geometry_msgs/Point"); "" for a
 *  primitive. Array and bound suffixes are dropped. */
std::string QualifiedFieldType(const std::string & field_type, const std::string & package);

}  // namespace iii_drone::utils::flight_recorder
