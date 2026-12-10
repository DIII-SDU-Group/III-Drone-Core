#include "iii_drone_core/utils/flight_recorder/message_definitions.hpp"

#include <fstream>
#include <sstream>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace iii_drone::utils::flight_recorder {

namespace {

const std::set<std::string> kPrimitives{
    "bool", "byte", "char", "float32", "float64", "int8", "uint8", "int16", "uint16",
    "int32", "uint32", "int64", "uint64", "string", "wstring", "time", "duration"};

const std::string kSeparator(80, '=');

std::vector<std::string> split(const std::string & text, char delimiter) {
    std::vector<std::string> parts;
    std::string part;
    std::istringstream stream(text);
    while (std::getline(stream, part, delimiter)) {
        parts.push_back(part);
    }
    return parts;
}

std::string trim(const std::string & text) {
    const auto first = text.find_first_not_of(" \t\r");
    if (first == std::string::npos) {
        return "";
    }
    const auto last = text.find_last_not_of(" \t\r");
    return text.substr(first, last - first + 1);
}

/** The base type of a field type: no array suffix, no string bound. */
std::string baseType(const std::string & field_type) {
    std::string base = field_type.substr(0, field_type.find('['));
    const auto bound = base.find("<=");
    if (bound != std::string::npos) {
        base = base.substr(0, bound);
    }
    return base;
}

/** The sections of an .action file (goal, result, feedback), split at "---" lines. */
std::vector<std::string> actionSections(const std::string & text) {
    std::vector<std::string> sections(1);
    for (const auto & line : split(text, '\n')) {
        if (trim(line) == "---") {
            sections.emplace_back();
        } else {
            sections.back() += line + "\n";
        }
    }
    return sections;
}

}  // namespace

InterfaceFileReader AmentInterfaceFileReader() {
    return [](const std::string & package, const std::string & relative_path) -> std::optional<std::string> {
        std::string share;
        try {
            share = ament_index_cpp::get_package_share_directory(package);
        } catch (const std::exception &) {  // silent: an unknown package is a missing definition
            return std::nullopt;
        }
        std::ifstream file(share + "/" + relative_path);
        if (!file) {
            return std::nullopt;
        }
        std::stringstream text;
        text << file.rdbuf();
        return text.str();
    };
}

std::string QualifiedFieldType(const std::string & field_type, const std::string & package) {
    const std::string base = baseType(field_type);
    if (kPrimitives.count(base) != 0) {
        return "";
    }
    if (base == "Header") {  // the legacy shorthand
        return "std_msgs/Header";
    }
    const auto parts = split(base, '/');
    if (parts.size() == 1) {
        return package + "/" + base;
    }
    // "pkg/msg/Name" and "pkg/Name" alike.
    return parts.front() + "/" + parts.back();
}

DefinitionCompleter::DefinitionCompleter(InterfaceFileReader reader) : reader_(std::move(reader)) {}

std::optional<std::string> DefinitionCompleter::actionSection(const std::string & package, const std::string & name) {
    static const std::vector<std::pair<std::string, int>> kSections{
        {"_FeedbackMessage", -1}, {"_SendGoal_Request", -2}, {"_SendGoal_Response", -3},
        {"_GetResult_Request", -4}, {"_GetResult_Response", -5},
        {"_Goal", 0}, {"_Result", 1}, {"_Feedback", 2}};
    for (const auto & [suffix, section] : kSections) {
        if (name.size() <= suffix.size() || name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0) {
            continue;
        }
        const std::string action = name.substr(0, name.size() - suffix.size());
        const auto text = reader_(package, "action/" + action + ".action");
        if (!text) {
            return std::nullopt;
        }
        const std::string prefix = package + "/" + action;
        switch (section) {
            case -1: return "unique_identifier_msgs/UUID goal_id\n" + prefix + "_Feedback feedback\n";
            case -2: return "unique_identifier_msgs/UUID goal_id\n" + prefix + "_Goal goal\n";
            case -3: return std::string("bool accepted\nbuiltin_interfaces/Time stamp\n");
            case -4: return std::string("unique_identifier_msgs/UUID goal_id\n");
            case -5: return "int8 status\n" + prefix + "_Result result\n";
            default: {
                const auto sections = actionSections(*text);
                if (static_cast<size_t>(section) >= sections.size()) {
                    return std::nullopt;
                }
                return sections[static_cast<size_t>(section)];
            }
        }
    }
    return std::nullopt;
}

std::optional<DefinitionCompleter::Resolved> DefinitionCompleter::resolve(const std::string & type) {
    const auto parts = split(type, '/');
    if (parts.size() < 2) {
        return std::nullopt;
    }
    Resolved resolved;
    resolved.package = parts.front();
    resolved.name = parts.back();
    const std::string kind = parts.size() == 3 ? parts[1] : "";
    std::optional<std::string> raw;
    if (kind != "action") {
        raw = reader_(resolved.package, "msg/" + resolved.name + ".msg");
    }
    if (!raw && kind != "msg") {
        raw = actionSection(resolved.package, resolved.name);
    }
    if (!raw) {
        return std::nullopt;
    }
    // Every field type package-qualified, its dependency noted once.
    std::set<std::string> seen;
    for (const auto & line : split(*raw, '\n')) {
        const std::string content = trim(line.substr(0, line.find('#')));
        if (content.empty()) {
            resolved.text += line + "\n";
            continue;
        }
        const auto space = content.find_first_of(" \t");
        const std::string field_type = content.substr(0, space);
        const std::string qualified = QualifiedFieldType(field_type, resolved.package);
        if (qualified.empty()) {
            resolved.text += line + "\n";
            continue;
        }
        const std::string suffix = field_type.substr(baseType(field_type).size());
        resolved.text += qualified + suffix + (space == std::string::npos ? "" : content.substr(space)) + "\n";
        if (seen.insert(qualified).second) {
            resolved.dependencies.push_back(qualified);
        }
    }
    return resolved;
}

std::optional<std::string> DefinitionCompleter::Definition(const std::string & type) {
    const auto root = resolve(type);
    if (!root) {
        return std::nullopt;
    }
    std::string definition = root->text;
    std::set<std::string> written{root->package + "/" + root->name};
    std::vector<std::string> pending(root->dependencies.rbegin(), root->dependencies.rend());
    while (!pending.empty()) {
        const std::string dependency = pending.back();
        pending.pop_back();
        if (!written.insert(dependency).second) {
            continue;
        }
        const auto resolved = resolve(dependency);
        if (!resolved) {
            return std::nullopt;
        }
        definition += kSeparator + "\nMSG: " + dependency + "\n" + resolved->text;
        for (auto it = resolved->dependencies.rbegin(); it != resolved->dependencies.rend(); ++it) {
            pending.push_back(*it);
        }
    }
    return definition;
}

}  // namespace iii_drone::utils::flight_recorder
