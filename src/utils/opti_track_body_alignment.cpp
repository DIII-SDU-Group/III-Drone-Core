/*****************************************************************************/
// Includes
/*****************************************************************************/

#include "iii_drone_core/utils/opti_track_body_alignment.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/Dense>

using namespace iii_drone::utils::opti_track_body_alignment;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
/** Rotation-rate estimate span for the delay search [s]. */
constexpr double kRateSpanS = 0.05;
/** Step of the fit grid and of the delay search [s]. */
constexpr double kLagStepS = 0.005;
/** A gap longer than this in either stream splits it [s]. */
constexpr double kMaxGapS = 0.1;
/** Window rotation angles may differ by this factor before a window is an outlier. */
constexpr double kAngleRatioLimit = 1.5;

using Eigen::Matrix3d;
using Eigen::Vector3d;

Eigen::Quaterniond toEigen(const Quaternion & q) {
    return Eigen::Quaterniond(q[0], q[1], q[2], q[3]);
}

Quaternion fromEigen(const Eigen::Quaterniond & q) {
    return {q.w(), q.x(), q.y(), q.z()};
}

/** Rotation vector (axis times angle) of a unit quaternion, angle in [0, pi]. */
Vector3d rotationVector(Eigen::Quaterniond q) {
    if (q.w() < 0.0) {
        q.coeffs() *= -1.0;
    }
    const Vector3d v = q.vec();
    const double s = v.norm();
    if (s < 1.0e-12) {
        return 2.0 * v;
    }
    return v / s * (2.0 * std::atan2(s, q.w()));
}

Eigen::Quaterniond fromRotationVector(const Vector3d & v) {
    const double angle = v.norm();
    if (angle < 1.0e-12) {
        return Eigen::Quaterniond(1.0, 0.5 * v.x(), 0.5 * v.y(), 0.5 * v.z()).normalized();
    }
    return Eigen::Quaterniond(Eigen::AngleAxisd(angle, v / angle));
}

/** Samples of an orientation stream, interpolated with slerp. */
template <typename Sample, typename Get>
bool interpolate(const std::deque<Sample> & samples, int64_t time_ns, Get get, Eigen::Quaterniond & out) {
    if (samples.empty() || time_ns < samples.front().time_ns || time_ns > samples.back().time_ns) {
        return false;
    }
    auto upper = std::lower_bound(
        samples.begin(), samples.end(), time_ns,
        [](const Sample & sample, int64_t t) { return sample.time_ns < t; }
    );
    if (upper == samples.begin()) {
        out = toEigen(get(*upper));
        return true;
    }
    auto lower = upper - 1;
    if (upper == samples.end()) {
        out = toEigen(get(*lower));
        return true;
    }
    const int64_t span = upper->time_ns - lower->time_ns;
    if (span > static_cast<int64_t>(kMaxGapS * 1.0e9)) {
        return false;
    }
    const double fraction = span > 0 ? static_cast<double>(time_ns - lower->time_ns) / span : 0.0;
    out = toEigen(get(*lower)).slerp(fraction, toEigen(get(*upper)));
    return true;
}

double pearson(const std::vector<double> & a, const std::vector<double> & b) {
    const std::size_t n = a.size();
    if (n < 3) {
        return 0.0;
    }
    double mean_a = 0.0;
    double mean_b = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        mean_a += a[i];
        mean_b += b[i];
    }
    mean_a /= n;
    mean_b /= n;
    double ab = 0.0;
    double aa = 0.0;
    double bb = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        ab += (a[i] - mean_a) * (b[i] - mean_b);
        aa += (a[i] - mean_a) * (a[i] - mean_a);
        bb += (b[i] - mean_b) * (b[i] - mean_b);
    }
    if (aa <= 0.0 || bb <= 0.0) {
        return 0.0;
    }
    return ab / std::sqrt(aa * bb);
}

struct WindowPair {
    Vector3d body;  // rigid-body axes
    Vector3d fc;    // flight-controller axes
    double weight;
};

/** R minimising sum w |fc - R body|^2 (weighted Kabsch). */
Matrix3d kabsch(const std::vector<WindowPair> & pairs) {
    Matrix3d h = Matrix3d::Zero();
    for (const auto & pair : pairs) {
        h += pair.weight * pair.body * pair.fc.transpose();
    }
    Eigen::JacobiSVD<Matrix3d> svd(h, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Matrix3d u = svd.matrixU();
    const Matrix3d v = svd.matrixV();
    Matrix3d d = Matrix3d::Identity();
    d(2, 2) = (v * u.transpose()).determinant() < 0.0 ? -1.0 : 1.0;
    return v * d * u.transpose();
}

double angleBetween(const Vector3d & a, const Vector3d & b) {
    const double na = a.norm();
    const double nb = b.norm();
    if (na < 1.0e-12 || nb < 1.0e-12) {
        return 0.0;
    }
    return std::atan2(a.cross(b).norm(), a.dot(b));
}

}  // namespace

Quaternion iii_drone::utils::opti_track_body_alignment::AlignmentQuaternion(const BodyAlignment & alignment) {
    const Eigen::Quaterniond q =
        Eigen::AngleAxisd(alignment.yaw_deg * kDeg, Vector3d::UnitZ()) *
        Eigen::AngleAxisd(alignment.pitch_deg * kDeg, Vector3d::UnitY()) *
        Eigen::AngleAxisd(alignment.roll_deg * kDeg, Vector3d::UnitX());
    return fromEigen(q.normalized());
}

BodyAlignment iii_drone::utils::opti_track_body_alignment::AlignmentFromQuaternion(const Quaternion & fc_from_body) {
    const Matrix3d r = toEigen(fc_from_body).normalized().toRotationMatrix();
    BodyAlignment alignment;
    alignment.pitch_deg = std::asin(std::clamp(-r(2, 0), -1.0, 1.0)) / kDeg;
    alignment.roll_deg = std::atan2(r(2, 1), r(2, 2)) / kDeg;
    alignment.yaw_deg = std::atan2(r(1, 0), r(0, 0)) / kDeg;
    return alignment;
}

Quaternion iii_drone::utils::opti_track_body_alignment::ApplyAlignment(
    const Quaternion & ned_from_body,
    const Quaternion & fc_from_body
) {
    const Eigen::Quaterniond result = toEigen(ned_from_body) * toEigen(fc_from_body).conjugate();
    return fromEigen(result.normalized());
}

BodyAlignmentCalibrator::BodyAlignmentCalibrator(const CalibrationCriteria & criteria)
    : criteria_(criteria) {}

const CalibrationCriteria & BodyAlignmentCalibrator::criteria() const {
    return criteria_;
}

std::size_t BodyAlignmentCalibrator::body_samples() const {
    return body_.size();
}

std::size_t BodyAlignmentCalibrator::gyro_samples() const {
    return gyro_.size();
}

void BodyAlignmentCalibrator::Reset() {
    body_.clear();
    gyro_.clear();
}

void BodyAlignmentCalibrator::prune(int64_t newest_ns) {
    const int64_t oldest = newest_ns - static_cast<int64_t>(criteria_.max_history_s * 1.0e9);
    while (!body_.empty() && body_.front().time_ns < oldest) {
        body_.pop_front();
    }
    while (!gyro_.empty() && gyro_.front().time_ns < oldest) {
        gyro_.pop_front();
    }
}

void BodyAlignmentCalibrator::AddBodyOrientation(int64_t time_ns, const Quaternion & ned_from_body) {
    if (!body_.empty() && time_ns <= body_.back().time_ns) {
        return;
    }
    Eigen::Quaterniond q = toEigen(ned_from_body).normalized();
    // Keep consecutive quaternions in one hemisphere for slerp.
    if (!body_.empty() && toEigen(body_.back().orientation).dot(q) < 0.0) {
        q.coeffs() *= -1.0;
    }
    body_.push_back({time_ns, fromEigen(q)});
    prune(time_ns);
}

void BodyAlignmentCalibrator::AddGyro(int64_t time_ns, const Vector3 & rate_rad_s) {
    if (!gyro_.empty() && time_ns <= gyro_.back().time_ns) {
        return;
    }
    Quaternion integrated{1.0, 0.0, 0.0, 0.0};
    if (!gyro_.empty()) {
        const auto & last = gyro_.back();
        const double dt = static_cast<double>(time_ns - last.time_ns) * 1.0e-9;
        Eigen::Quaterniond q = toEigen(last.integrated);
        if (dt <= kMaxGapS) {
            // Trapezoidal rate over the interval, body-frame increment.
            const Vector3d rate = 0.5 * (Vector3d(last.rate[0], last.rate[1], last.rate[2]) +
                                         Vector3d(rate_rad_s[0], rate_rad_s[1], rate_rad_s[2]));
            q = (q * fromRotationVector(rate * dt)).normalized();
        }
        integrated = fromEigen(q);
    }
    gyro_.push_back({time_ns, rate_rad_s, integrated});
    prune(time_ns);
}

CalibrationEstimate BodyAlignmentCalibrator::Fit() const {
    CalibrationEstimate estimate;
    const auto required = [&](double value, double target) {
        return target > 0.0 ? std::clamp(value / target, 0.0, 1.0) : 1.0;
    };
    estimate.hint = "keep moving the aircraft by hand: turn it, tilt it forward and back, and roll it left and right";
    if (body_.size() < 10 || gyro_.size() < 10) {
        if (gyro_.size() < 10) {
            estimate.hint = "waiting for the flight controller's gyro";
        } else if (body_.size() < 10) {
            estimate.hint = "waiting for OptiTrack poses of the rigid body";
        }
        return estimate;
    }

    const auto body_at = [&](int64_t t, Eigen::Quaterniond & q) {
        return interpolate(body_, t, [](const BodySample & s) { return s.orientation; }, q);
    };
    const auto gyro_at = [&](int64_t t, Eigen::Quaterniond & q) {
        return interpolate(gyro_, t, [](const GyroSample & s) { return s.integrated; }, q);
    };

    // Both streams on one uniform grid, so the delay search and the windows
    // are index shifts instead of repeated interpolation.
    const int64_t step_ns = static_cast<int64_t>(kLagStepS * 1.0e9);
    const int64_t start = std::max(body_.front().time_ns, gyro_.front().time_ns);
    const int64_t end = std::min(body_.back().time_ns, gyro_.back().time_ns);
    const long lag_steps = static_cast<long>(std::lround(criteria_.max_lag_s / kLagStepS));
    const long window_steps = std::max(1L, static_cast<long>(std::lround(criteria_.window_s / kLagStepS)));
    const long rate_steps = std::max(1L, static_cast<long>(std::lround(kRateSpanS / kLagStepS)));
    if (end - start < (window_steps + 2 * lag_steps + rate_steps) * step_ns) {
        return estimate;
    }
    const std::size_t count = static_cast<std::size_t>((end - start) / step_ns) + 1;
    std::vector<Eigen::Quaterniond> gyro_grid(count);
    std::vector<Eigen::Quaterniond> body_grid(count);
    std::vector<char> gyro_ok(count, 0);
    std::vector<char> body_ok(count, 0);
    for (std::size_t k = 0; k < count; ++k) {
        const int64_t t = start + static_cast<int64_t>(k) * step_ns;
        gyro_ok[k] = gyro_at(t, gyro_grid[k]) ? 1 : 0;
        body_ok[k] = body_at(t, body_grid[k]) ? 1 : 0;
    }
    const auto relative = [](const std::vector<Eigen::Quaterniond> & grid, std::size_t a, std::size_t b) {
        return rotationVector(grid[a].conjugate() * grid[b]);
    };

    // Delay: OptiTrack reaches the relay later than the gyro. The rotation
    // rate magnitude does not depend on the axes, so it aligns the streams
    // before the axes are known.
    const std::size_t rate_count = count - static_cast<std::size_t>(rate_steps);
    std::vector<double> gyro_rate(rate_count, -1.0);
    std::vector<double> body_rate(rate_count, -1.0);
    for (std::size_t k = 0; k < rate_count; ++k) {
        const std::size_t k2 = k + static_cast<std::size_t>(rate_steps);
        if (gyro_ok[k] && gyro_ok[k2]) {
            gyro_rate[k] = relative(gyro_grid, k, k2).norm();
        }
        if (body_ok[k] && body_ok[k2]) {
            body_rate[k] = relative(body_grid, k, k2).norm();
        }
    }
    double best_correlation = -1.0;
    long best_lag = 0;
    for (long lag = -lag_steps; lag <= lag_steps; ++lag) {
        std::vector<double> a;
        std::vector<double> b;
        a.reserve(rate_count);
        b.reserve(rate_count);
        for (long k = lag_steps; k + lag_steps < static_cast<long>(rate_count); k += 2) {
            const double g = gyro_rate[static_cast<std::size_t>(k)];
            const double m = body_rate[static_cast<std::size_t>(k + lag)];
            if (g >= 0.0 && m >= 0.0) {
                a.push_back(g);
                b.push_back(m);
            }
        }
        const double correlation = pearson(a, b);
        if (correlation > best_correlation) {
            best_correlation = correlation;
            best_lag = lag;
        }
    }
    estimate.lag_s = static_cast<double>(best_lag) * kLagStepS;
    estimate.lag_correlation = std::max(0.0, best_correlation);

    // Window rotations, each in its own body's axes.
    std::vector<WindowPair> pairs;
    const double min_rotation = criteria_.min_window_rotation_deg * kDeg;
    const long half_window = std::max(1L, window_steps / 2);
    for (long k = lag_steps; k + window_steps + lag_steps < static_cast<long>(count); k += half_window) {
        const std::size_t g0 = static_cast<std::size_t>(k);
        const std::size_t g1 = static_cast<std::size_t>(k + window_steps);
        const std::size_t b0 = static_cast<std::size_t>(k + best_lag);
        const std::size_t b1 = static_cast<std::size_t>(k + best_lag + window_steps);
        if (!gyro_ok[g0] || !gyro_ok[g1] || !body_ok[b0] || !body_ok[b1]) {
            continue;
        }
        const Vector3d fc = relative(gyro_grid, g0, g1);
        const Vector3d body = relative(body_grid, b0, b1);
        const double fc_angle = fc.norm();
        const double body_angle = body.norm();
        if (fc_angle < min_rotation || body_angle < min_rotation) {
            continue;
        }
        const double ratio = fc_angle / body_angle;
        if (ratio > kAngleRatioLimit || ratio < 1.0 / kAngleRatioLimit) {
            continue;  // a tracking dropout or a sensor glitch
        }
        pairs.push_back({body, fc, 0.5 * (fc_angle + body_angle)});
    }
    if (pairs.size() < 3) {
        estimate.progress = 0.0;
        return estimate;
    }

    // Fit, drop gross outliers, fit again.
    Matrix3d r = kabsch(pairs);
    {
        std::vector<double> errors;
        for (const auto & pair : pairs) {
            errors.push_back(angleBetween(pair.fc, r * pair.body));
        }
        std::vector<double> sorted = errors;
        std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
        const double limit = std::max(3.0 * sorted[sorted.size() / 2], 2.0 * kDeg);
        std::vector<WindowPair> kept;
        for (std::size_t i = 0; i < pairs.size(); ++i) {
            if (errors[i] <= limit) {
                kept.push_back(pairs[i]);
            }
        }
        if (kept.size() >= 3) {
            pairs.swap(kept);
            r = kabsch(pairs);
        }
    }

    double total_weight = 0.0;
    double weighted_square = 0.0;
    Matrix3d spread = Matrix3d::Zero();
    for (const auto & pair : pairs) {
        const double error = angleBetween(pair.fc, r * pair.body);
        weighted_square += pair.weight * error * error;
        total_weight += pair.weight;
        const Vector3d axis = pair.body.normalized();
        spread += pair.weight * axis * axis.transpose();
    }
    spread /= total_weight;
    Eigen::SelfAdjointEigenSolver<Matrix3d> eigen(spread);
    const Vector3d values = eigen.eigenvalues();  // ascending
    const double largest = std::max(values(2), 1.0e-12);

    estimate.valid = true;
    estimate.fc_from_body = fromEigen(Eigen::Quaterniond(r).normalized());
    estimate.alignment = AlignmentFromQuaternion(estimate.fc_from_body);
    estimate.windows = pairs.size();
    // Windows overlap by half: each rotation is counted twice.
    estimate.rotation_deg = 0.5 * total_weight / kDeg;
    estimate.axis_spread = values(1) / largest;
    estimate.residual_deg = std::sqrt(weighted_square / total_weight) / kDeg;
    // Independent windows (half overlap) and the weakest constrained direction.
    const double independent = std::max(1.0, 0.5 * static_cast<double>(pairs.size()));
    estimate.uncertainty_deg =
        estimate.residual_deg / std::sqrt(independent * std::max(values(1), 1.0e-6) * 3.0);

    const double progress_rotation = required(estimate.rotation_deg, criteria_.required_rotation_deg);
    const double progress_spread = required(estimate.axis_spread, criteria_.min_axis_spread);
    const double progress_uncertainty = estimate.uncertainty_deg > 0.0
        ? std::clamp(criteria_.max_uncertainty_deg / estimate.uncertainty_deg, 0.0, 1.0)
        : 1.0;
    const double progress_lag = required(estimate.lag_correlation, criteria_.min_lag_correlation);
    estimate.progress = std::min({progress_rotation, progress_spread, progress_uncertainty, progress_lag});

    const bool residual_ok = estimate.residual_deg <= criteria_.max_residual_deg;
    estimate.converged = progress_rotation >= 1.0 && progress_spread >= 1.0 &&
        progress_uncertainty >= 1.0 && progress_lag >= 1.0 && residual_ok;

    if (estimate.converged) {
        estimate.hint = "calibration complete";
    } else if (progress_spread < 1.0) {
        // The axis rotated about least, in the rigid body's axes.
        const Vector3d weakest = eigen.eigenvectors().col(0);
        const char * axis = std::abs(weakest.z()) > std::max(std::abs(weakest.x()), std::abs(weakest.y()))
            ? "turn it about the vertical (yaw)"
            : (std::abs(weakest.x()) > std::abs(weakest.y())
                ? "roll it left and right"
                : "tilt it nose up and nose down");
        estimate.hint = std::string("rotate about more axes: ") + axis;
    } else if (!residual_ok) {
        estimate.hint = "the rotations do not agree: hold the aircraft rigidly, keep the markers visible, avoid knocks";
    } else if (progress_lag < 1.0) {
        estimate.hint = "make clearer turns: rotate a bit faster, then pause";
    } else if (progress_rotation < 1.0) {
        estimate.hint = "keep rotating the aircraft by hand";
    } else {
        estimate.hint = "keep moving: tilt and turn the aircraft a few more times";
    }
    return estimate;
}

const char * iii_drone::utils::opti_track_body_alignment::SessionStateName(SessionState state) {
    switch (state) {
        case SessionState::IDLE: return "idle";
        case SessionState::COLLECTING: return "collecting";
        case SessionState::SUCCEEDED: return "succeeded";
        case SessionState::FAILED: return "failed";
        case SessionState::CANCELLED: return "cancelled";
    }
    return "idle";
}

CalibrationSession::CalibrationSession(double timeout_s)
    : timeout_s_(timeout_s) {}

bool CalibrationSession::Start(int64_t now_ns, const std::string & session_id, std::string & reason) {
    if (state_ == SessionState::COLLECTING) {
        reason = "a calibration is already running (" + session_id_ + "); cancel it first";
        return false;
    }
    state_ = SessionState::COLLECTING;
    session_id_ = session_id;
    start_ns_ = now_ns;
    end_ns_ = 0;
    estimate_ = CalibrationEstimate();
    result_ = BodyAlignment();
    message_ = "move the aircraft by hand: turn it, tilt it forward and back, and roll it left and right";
    return true;
}

bool CalibrationSession::Cancel(int64_t now_ns, const std::string & reason) {
    if (state_ != SessionState::COLLECTING) {
        return false;
    }
    state_ = SessionState::CANCELLED;
    end_ns_ = now_ns;
    message_ = reason;
    return true;
}

void CalibrationSession::Abort(int64_t now_ns, const std::string & reason) {
    if (state_ != SessionState::COLLECTING) {
        return;
    }
    state_ = SessionState::FAILED;
    end_ns_ = now_ns;
    message_ = reason;
}

void CalibrationSession::Update(int64_t now_ns, const CalibrationEstimate & estimate) {
    if (state_ != SessionState::COLLECTING) {
        return;
    }
    estimate_ = estimate;
    if (estimate.converged) {
        state_ = SessionState::SUCCEEDED;
        end_ns_ = now_ns;
        result_ = estimate.alignment;
        message_ = "calibration complete";
        return;
    }
    message_ = estimate.hint;
    if (elapsed_s(now_ns) > timeout_s_) {
        state_ = SessionState::FAILED;
        end_ns_ = now_ns;
        message_ = "timed out before the fit was good enough: " + estimate.hint;
    }
}

bool CalibrationSession::collecting() const {
    return state_ == SessionState::COLLECTING;
}

SessionState CalibrationSession::state() const {
    return state_;
}

const std::string & CalibrationSession::session_id() const {
    return session_id_;
}

const std::string & CalibrationSession::message() const {
    return message_;
}

double CalibrationSession::elapsed_s(int64_t now_ns) const {
    if (state_ == SessionState::IDLE) {
        return 0.0;
    }
    const int64_t end = end_ns_ != 0 ? end_ns_ : now_ns;
    return static_cast<double>(end - start_ns_) * 1.0e-9;
}

double CalibrationSession::timeout_s() const {
    return timeout_s_;
}

const CalibrationEstimate & CalibrationSession::estimate() const {
    return estimate_;
}

const BodyAlignment & CalibrationSession::result() const {
    return result_;
}
