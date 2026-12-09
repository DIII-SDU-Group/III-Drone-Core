/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_core/utils/opti_track_calibration_file.hpp>

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>

using namespace iii_drone::utils::opti_track_calibration_file;
using iii_drone::utils::opti_track_body_alignment::BodyAlignment;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace {

std::string trim(const std::string & text) {
    const auto first = text.find_first_not_of(" \t\r");
    if (first == std::string::npos) {
        return "";
    }
    const auto last = text.find_last_not_of(" \t\r");
    return text.substr(first, last - first + 1);
}

// A YAML scalar as the Runtime API writes it: plain, or a double- or
// single-quoted string. False (and why) for anything else.
bool scalar(const std::string & raw, std::string & value, std::string & error) {
    if (raw.empty()) {
        value.clear();
        return true;
    }
    if (raw.front() == '"') {
        std::string out;
        std::size_t i = 1;
        for (; i < raw.size() && raw[i] != '"'; ++i) {
            if (raw[i] == '\\') {
                if (i + 1 >= raw.size()) {
                    error = "unterminated escape";
                    return false;
                }
                const char escaped = raw[++i];
                switch (escaped) {
                    case '"': out += '"'; break;
                    case '\\': out += '\\'; break;
                    case '/': out += '/'; break;
                    case 'n': out += '\n'; break;
                    case 't': out += '\t'; break;
                    default:
                        error = std::string("unsupported escape \\") + escaped;
                        return false;
                }
            } else {
                out += raw[i];
            }
        }
        if (i >= raw.size()) {
            error = "unterminated string";
            return false;
        }
        const std::string rest = trim(raw.substr(i + 1));
        if (!rest.empty() && rest.front() != '#') {
            error = "text after a string";
            return false;
        }
        value = out;
        return true;
    }
    if (raw.front() == '\'') {
        std::string out;
        std::size_t i = 1;
        for (; i < raw.size(); ++i) {
            if (raw[i] == '\'') {
                if (i + 1 < raw.size() && raw[i + 1] == '\'') {
                    out += '\'';
                    ++i;
                    continue;
                }
                break;
            }
            out += raw[i];
        }
        if (i >= raw.size()) {
            error = "unterminated string";
            return false;
        }
        const std::string rest = trim(raw.substr(i + 1));
        if (!rest.empty() && rest.front() != '#') {
            error = "text after a string";
            return false;
        }
        value = out;
        return true;
    }
    if (raw.front() == '[' || raw.front() == '{' || raw.front() == '&' || raw.front() == '*' ||
        raw.front() == '|' || raw.front() == '>' || raw.front() == '!') {
        error = "not a plain scalar";
        return false;
    }
    const auto comment = raw.find(" #");
    value = trim(comment == std::string::npos ? raw : raw.substr(0, comment));
    return true;
}

bool parseNumber(const std::string & text, double & value) {
    if (text.empty()) {
        return false;
    }
    errno = 0;
    char * end = nullptr;
    value = std::strtod(text.c_str(), &end);
    return errno == 0 && end != text.c_str() && *end == '\0' && std::isfinite(value);
}

bool parseInteger(const std::string & text, int64_t & value) {
    if (text.empty()) {
        return false;
    }
    errno = 0;
    char * end = nullptr;
    const long long parsed = std::strtoll(text.c_str(), &end, 10);
    if (errno != 0 || end == text.c_str() || *end != '\0') {
        return false;
    }
    value = static_cast<int64_t>(parsed);
    return true;
}

std::string number(double value) {
    std::ostringstream stream;
    stream << value;
    return stream.str();
}

enum class ReadResult { OK, MISSING, FAILED };

ReadResult readFile(const std::string & path, std::string & text, std::string & error) {
    std::error_code status_error;
    const auto status = std::filesystem::status(path, status_error);
    if (status.type() == std::filesystem::file_type::not_found) {
        return ReadResult::MISSING;
    }
    if (status_error || status.type() != std::filesystem::file_type::regular) {
        error = "is not a readable regular file";
        return ReadResult::FAILED;
    }
    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        error = "cannot be read";
        return ReadResult::FAILED;
    }
    std::ostringstream buffer;
    char chunk[4096];
    std::size_t total = 0;
    while (stream.read(chunk, sizeof(chunk)) || stream.gcount() > 0) {
        total += static_cast<std::size_t>(stream.gcount());
        if (total > kMaxCalibrationFileBytes) {
            error = "is larger than " + std::to_string(kMaxCalibrationFileBytes) + " bytes";
            return ReadResult::FAILED;
        }
        buffer.write(chunk, stream.gcount());
    }
    if (stream.bad()) {
        error = "cannot be read";
        return ReadResult::FAILED;
    }
    text = buffer.str();
    return ReadResult::OK;
}

}  // namespace

std::optional<StoredCalibration> iii_drone::utils::opti_track_calibration_file::ParseCalibration(
    const std::string & text,
    std::string & error
) {
    std::map<std::string, std::string> values;
    std::istringstream lines(text);
    std::string line;
    int number_of_line = 0;
    while (std::getline(lines, line)) {
        ++number_of_line;
        const std::string content = trim(line);
        if (content.empty() || content.front() == '#' || content == "---") {
            continue;
        }
        if (line.front() == ' ' || line.front() == '\t') {
            error = "line " + std::to_string(number_of_line) + " is indented: not a flat calibration file";
            return std::nullopt;
        }
        const auto colon = content.find(':');
        if (colon == std::string::npos || colon == 0) {
            error = "line " + std::to_string(number_of_line) + " is not 'key: value'";
            return std::nullopt;
        }
        const std::string key = trim(content.substr(0, colon));
        std::string value;
        std::string scalar_error;
        if (!scalar(trim(content.substr(colon + 1)), value, scalar_error)) {
            error = "line " + std::to_string(number_of_line) + " (" + key + "): " + scalar_error;
            return std::nullopt;
        }
        if (!values.emplace(key, value).second) {
            error = key + " is given twice";
            return std::nullopt;
        }
    }

    const auto field = [&values](const char * key) -> const std::string * {
        const auto found = values.find(key);
        return found == values.end() ? nullptr : &found->second;
    };

    const std::string * schema = field("schema");
    if (schema == nullptr) {
        error = "no schema (expected " + std::string(kCalibrationSchema) + ")";
        return std::nullopt;
    }
    if (*schema != kCalibrationSchema) {
        error = "schema is " + *schema + ", expected " + kCalibrationSchema;
        return std::nullopt;
    }

    StoredCalibration calibration;
    const std::string * rigid_body = field("rigid_body_id");
    if (rigid_body == nullptr || !parseInteger(*rigid_body, calibration.rigid_body_id) ||
        calibration.rigid_body_id < 0) {
        error = "rigid_body_id must be an integer >= 0";
        return std::nullopt;
    }

    struct Angle {
        const char * key;
        double limit;
        double * target;
    };
    const Angle angles[] = {
        {"body_alignment_roll_deg", 180.0, &calibration.alignment.roll_deg},
        {"body_alignment_pitch_deg", 90.0, &calibration.alignment.pitch_deg},
        {"body_alignment_yaw_deg", 180.0, &calibration.alignment.yaw_deg},
    };
    for (const auto & angle : angles) {
        const std::string * text_value = field(angle.key);
        double value = 0.0;
        if (text_value == nullptr || !parseNumber(*text_value, value)) {
            error = std::string(angle.key) + " must be a finite number";
            return std::nullopt;
        }
        if (value < -angle.limit || value > angle.limit) {
            error = std::string(angle.key) + " must be in [" + number(-angle.limit) + ", " +
                number(angle.limit) + "] deg, got " + number(value);
            return std::nullopt;
        }
        *angle.target = value;
    }
    if (const std::string * at = field("calibrated_at")) {
        calibration.calibrated_at = *at;
    }
    if (const std::string * source = field("source")) {
        calibration.source = *source;
    }
    if (const std::string * session = field("session_id")) {
        calibration.session_id = *session;
    }
    return calibration;
}

CalibrationLoad iii_drone::utils::opti_track_calibration_file::LoadCalibration(
    const std::string & path,
    int64_t rigid_body_id
) {
    CalibrationLoad load;
    const std::string recalibrate = "; calibrate with iii opti-track calibrate (or the GUI Flight page)";

    std::string text;
    std::string error;
    const ReadResult read = readFile(path, text, error);
    if (read == ReadResult::MISSING) {
        load.reason = "no calibration file at " + path + recalibrate;
        return load;
    }
    std::optional<StoredCalibration> primary;
    if (read == ReadResult::OK) {
        primary = ParseCalibration(text, error);
    }
    if (primary) {
        if (primary->rigid_body_id != rigid_body_id) {
            load.reason = "the calibration in " + path + " is for rigid body " +
                std::to_string(primary->rigid_body_id) + ", the relay is configured for rigid body " +
                std::to_string(rigid_body_id) + recalibrate;
            return load;
        }
        load.calibrated = true;
        load.calibration = *primary;
        return load;
    }

    // Unreadable or invalid: the previous valid calibration, if it is one of this rigid body.
    const std::string invalid = "calibration file " + path + " " +
        (read == ReadResult::FAILED ? error : "is invalid: " + error);
    const std::string backup_path = path + kBackupSuffix;
    std::string backup_text;
    std::string backup_error;
    const ReadResult backup_read = readFile(backup_path, backup_text, backup_error);
    std::optional<StoredCalibration> backup;
    if (backup_read == ReadResult::OK) {
        backup = ParseCalibration(backup_text, backup_error);
    }
    if (backup && backup->rigid_body_id == rigid_body_id) {
        load.calibrated = true;
        load.calibration = *backup;
        load.from_backup = true;
        load.reason = invalid + "; using the previous calibration in " + backup_path;
        return load;
    }
    load.reason = invalid;
    if (backup) {
        load.reason += "; the backup " + backup_path + " is for rigid body " +
            std::to_string(backup->rigid_body_id);
    } else if (backup_read != ReadResult::MISSING) {
        load.reason += "; the backup " + backup_path + " is unusable too";
    }
    load.reason += recalibrate;
    return load;
}
