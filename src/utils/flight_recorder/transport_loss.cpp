#include "iii_drone_core/utils/flight_recorder/transport_loss.hpp"

#include <algorithm>
#include <cstring>
#include <sstream>

#include <rcutils/logging.h>

namespace iii_drone::utils::flight_recorder {

namespace {

// rosbag2_transport 0.26 (Jazzy), RecorderImpl::stop().
constexpr const char * kRosbag2TotalFormat = "Number of messages lost on the transport layer: %lu";
constexpr const char * kRosbag2RecorderLogger = "rosbag2_recorder";

bool IsRecordingGap(const TopicTransportLoss & loss) {
    return loss.reliable && loss.lost > 0;
}

}  // namespace

TransportLossTracker::TransportLossTracker(double handshake_window_s)
    : handshake_window_s_(handshake_window_s) {}

bool TransportLossTracker::IsNew(const std::string & topic) const {
    return topics_.find(topic) == topics_.end();
}

void TransportLossTracker::Observe(
    const std::string & topic, bool reliable, uint64_t publishers, uint64_t total_lost, double now_s) {
    auto [entry, inserted] = topics_.try_emplace(topic);
    State & state = entry->second;
    if (inserted) {
        state.reliable = reliable;
        state.match_s = now_s;
        state.publishers = publishers;
    } else if (publishers > state.publishers) {
        state.match_s = now_s;
    }
    state.publishers = publishers;
    if (total_lost <= state.total_lost) {
        return;  // silent: nothing new (a count never goes down)
    }
    const uint64_t added = total_lost - state.total_lost;
    state.total_lost = total_lost;
    if (state.reliable && now_s - state.match_s <= handshake_window_s_) {
        state.lost_at_match += added;
    } else {
        state.lost += added;
    }
}

std::vector<TopicTransportLoss> TransportLossTracker::Losses() const {
    std::vector<TopicTransportLoss> losses;
    for (const auto & [topic, state] : topics_) {
        if (state.lost == 0 && state.lost_at_match == 0) {
            continue;
        }
        losses.push_back({topic, state.reliable, state.lost, state.lost_at_match});
    }
    return losses;
}

std::vector<LossLogLine> TransportLossReport(std::vector<TopicTransportLoss> losses) {
    losses.erase(std::remove_if(losses.begin(), losses.end(),
                                [](const TopicTransportLoss & loss) {
                                    return loss.lost == 0 && loss.lost_at_match == 0;
                                }),
                 losses.end());
    std::vector<LossLogLine> lines;
    if (losses.empty()) {
        return lines;
    }
    std::sort(losses.begin(), losses.end(), [](const TopicTransportLoss & a, const TopicTransportLoss & b) {
        if (IsRecordingGap(a) != IsRecordingGap(b)) {
            return IsRecordingGap(a);
        }
        if (a.lost + a.lost_at_match != b.lost + b.lost_at_match) {
            return a.lost + a.lost_at_match > b.lost + b.lost_at_match;
        }
        return a.topic < b.topic;
    });

    uint64_t reliable_lost = 0;
    uint64_t best_effort_lost = 0;
    uint64_t lost_at_match = 0;
    for (const auto & loss : losses) {
        if (loss.reliable && loss.lost > 0) {
            reliable_lost += loss.lost;
            std::ostringstream text;
            text << "Messages lost on the transport layer on '" << loss.topic << "' (reliable): " << loss.lost
                 << " while recording; the publisher dropped them from its history before the recorder took them "
                    "(the recording has a gap)";
            lines.push_back({LossLogLevel::kWarn, text.str()});
        }
        if (!loss.reliable && loss.lost > 0) {
            best_effort_lost += loss.lost;
            std::ostringstream text;
            text << "Messages lost on the transport layer on '" << loss.topic << "' (best effort): " << loss.lost
                 << "; a best-effort sample that does not arrive is not resent";
            lines.push_back({LossLogLevel::kInfo, text.str()});
        }
        if (loss.lost_at_match > 0) {
            lost_at_match += loss.lost_at_match;
            std::ostringstream text;
            text << "Messages lost on the transport layer on '" << loss.topic << "' (reliable, at a publisher match): "
                 << loss.lost_at_match
                 << "; published before the subscription matched and gone from the publisher's history before the "
                    "recorder fetched them (not a gap in the recording)";
            lines.push_back({LossLogLevel::kInfo, text.str()});
        }
    }
    std::ostringstream total;
    total << "Number of messages lost on the transport layer: " << (reliable_lost + best_effort_lost)
          << " (reliable topics " << reliable_lost << ", best-effort topics " << best_effort_lost
          << "; not counted: " << lost_at_match << " published before a publisher match)";
    lines.push_back({reliable_lost > 0 ? LossLogLevel::kWarn : LossLogLevel::kInfo, total.str()});
    return lines;
}

bool IsRosbag2TransportLossTotal(const char * logger_name, int severity, const char * format) {
    return logger_name != nullptr && format != nullptr && severity == RCUTILS_LOG_SEVERITY_WARN &&
           std::strcmp(logger_name, kRosbag2RecorderLogger) == 0 && std::strcmp(format, kRosbag2TotalFormat) == 0;
}

}  // namespace iii_drone::utils::flight_recorder
