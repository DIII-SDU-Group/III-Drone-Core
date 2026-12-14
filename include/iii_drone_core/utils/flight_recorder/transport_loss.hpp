#pragma once

/*
 * The flight recorder's per-topic transport-loss report (docs/flight-data.md
 * "Transport loss").
 *
 * rosbag2's recorder (Jazzy) counts the samples the middleware reports lost
 * to its subscriptions (RMW message-lost events) and, at the end of a
 * recording, logs one total: "[WARN] ... Number of messages lost on the
 * transport layer: N". Which topic lost them it logs only at DEBUG, so a
 * flight's record said that something was lost, never what.
 *
 * Most of those losses are not samples the recording missed. When the
 * recorder's reliable subscription matches a publisher, Fast DDS (2.14)
 * treats the publisher's history as owed to it; if the publisher drops the
 * oldest of those samples from its history (a newer one replaced it) before
 * the recorder fetched it, the second heartbeat counts it lost. Those samples
 * were published before the subscription matched. Seen on the workstation
 * SIM (N70, 2026-12-12): one lost within 5 ms of the subscription on /clock
 * (reliable volatile, 250 Hz), /mission/modes/<mode>/status and
 * /simulation/ground_truth/conductors/geometry (reliable transient-local,
 * keep-last 1, 2-10 Hz), once in about one recording of four.
 *
 * TransportLossTracker reads every subscription's cumulative message-lost
 * count about once a second and attributes each increase:
 *
 * - best effort: a best-effort sample that does not arrive is not resent
 *   (the publisher chose so); a recording-completeness figure, INFO;
 * - reliable, within kHandshakeWindowS of the subscription appearing or its
 *   publisher count rising: the match's history handshake (published before
 *   the match, not a recording gap), INFO and not in the total;
 * - reliable otherwise: the publisher dropped samples from its history before
 *   the recorder took them (the recorder lagged or the publisher's history is
 *   too short): a recording gap, WARN.
 *
 * The total keeps rosbag2's text ("Number of messages lost on the transport
 * layer: N"), so the tools that sum it keep working; it counts the recording
 * gaps (reliable after the handshake, and best effort), at WARN when a
 * reliable topic lost samples after its handshake and INFO otherwise.
 */

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace iii_drone::utils::flight_recorder {

/** Seconds after a subscription appears, or its publisher count rises, in which
 *  a reliable loss is the match's history handshake. The publishers' heartbeat
 *  period (Fast DDS default 3 s) bounds when the handshake's loss is counted. */
constexpr double kHandshakeWindowS = 5.0;

/** The samples one recorded topic lost in the middleware. */
struct TopicTransportLoss {
    std::string topic;
    bool reliable = false;          // the recorder's subscription is reliable
    uint64_t lost = 0;              // lost while recording (best effort: every loss)
    uint64_t lost_at_match = 0;     // reliable: lost in a publisher match's history handshake
};

class TransportLossTracker {
public:
    explicit TransportLossTracker(double handshake_window_s = kHandshakeWindowS);

    /** True when `topic` has not been observed yet (the caller reads its QoS once). */
    bool IsNew(const std::string & topic) const;

    /** One reading of a subscription: its publisher count and its cumulative
     *  message-lost count from the middleware, at `now_s` (any monotonic clock).
     *  `reliable` counts only at the topic's first reading. */
    void Observe(const std::string & topic, bool reliable, uint64_t publishers, uint64_t total_lost, double now_s);

    std::vector<TopicTransportLoss> Losses() const;

private:
    struct State {
        bool reliable = false;
        double match_s = 0.0;  // the subscription appeared or its publisher count rose
        uint64_t publishers = 0;
        uint64_t total_lost = 0;
        uint64_t lost = 0;
        uint64_t lost_at_match = 0;
    };

    double handshake_window_s_;
    std::map<std::string, State> topics_;
};

enum class LossLogLevel { kInfo, kWarn };

struct LossLogLine {
    LossLogLevel level;
    std::string text;
};

/** The report's lines: one per topic that lost samples (reliable recording gaps
 *  first, then by count, then by name), then the total. Nothing when nothing
 *  was lost. */
std::vector<LossLogLine> TransportLossReport(std::vector<TopicTransportLoss> losses);

/** rosbag2's own end-of-recording total ("Number of messages lost on the
 *  transport layer: %lu" from the logger rosbag2_recorder), which the report
 *  replaces. */
bool IsRosbag2TransportLossTotal(const char * logger_name, int severity, const char * format);

}  // namespace iii_drone::utils::flight_recorder
