// The ground estimate learns only where the vehicle rests on the ground
// (GroundAltitudeEstimator). SIM soak-4 S011 (int3, 2026-12-12 21:48Z): the
// operator end's PX4 Land at an inspection waypoint descended onto conductor 4
// and disarmed there, 2.30 m up; the old estimator took every disarmed rest
// as ground (2.29 m), and the next activation's staging target 1.62 m up was
// refused ("Target altitude -0.677 m above ground estimate 2.294 m").

#include <gtest/gtest.h>

#include <chrono>
#include <string>

#include <iii_drone_core/control/ground_altitude_estimator.hpp>

using iii_drone::control::GroundAltitudeEstimator;
using iii_drone::control::GroundAltitudeObservation;
using iii_drone::control::GroundAltitudeOutcome;
using iii_drone::types::point_t;
using namespace std::chrono_literals;

// Positions are single precision (point_t): compare to 1e-5 m.

namespace {

class Rest {
public:
    explicit Rest(double max_rise_m = 1.0) {
        config_.window_size = 10;
        config_.max_rise_m = max_rise_m;
    }

    GroundAltitudeOutcome observe(double x, double y, double z, bool armed = false,
                                  bool cable_target = false, bool latched = false, bool on_cable = false) {
        GroundAltitudeObservation observation;
        now_ += 50ms;
        observation.now = now_;
        observation.position = point_t(x, y, z);
        observation.armed = armed;
        observation.has_cable_target = cable_target;
        observation.gripper_latched = latched;
        observation.on_cable = on_cable;
        return estimator_.Observe(observation, config_);
    }

    GroundAltitudeOutcome rest(double z, int samples = 20, double x = 0.0, double y = 0.0) {
        GroundAltitudeOutcome outcome = GroundAltitudeOutcome::Flying;
        for (int i = 0; i < samples; ++i) outcome = observe(x, y, z);
        return outcome;
    }

    void fly(double z = 5.0) {
        for (int i = 0; i < 20; ++i) observe(1.0, 2.0, z, true);
    }

    GroundAltitudeEstimator & estimator() { return estimator_; }
    GroundAltitudeEstimator::Config & config() { return config_; }
    std::string describe() const { return estimator_.Describe(now_); }
    void wait(std::chrono::milliseconds duration) { now_ += duration; }

private:
    GroundAltitudeEstimator estimator_;
    GroundAltitudeEstimator::Config config_;
    std::chrono::steady_clock::time_point now_{std::chrono::seconds(1000)};
};

}  // namespace

TEST(GroundAltitudeEstimator, StartsAtTheOriginAndSaysSo) {
    Rest rest;
    EXPECT_DOUBLE_EQ(rest.estimator().estimate(), 0.0);
    EXPECT_FALSE(rest.estimator().learned());
    EXPECT_NE(rest.describe().find("default"), std::string::npos) << rest.describe();
}

TEST(GroundAltitudeEstimator, LearnsTheFirstRestWhateverItsHeight) {
    Rest rest;
    EXPECT_EQ(rest.rest(0.8), GroundAltitudeOutcome::Learned);
    EXPECT_NEAR(rest.estimator().estimate(), 0.8, 1e-5);
    EXPECT_TRUE(rest.estimator().learned());
}

TEST(GroundAltitudeEstimator, TheMeanOfTheLastWindowOfSamples) {
    Rest rest;
    rest.rest(0.0, 10);
    rest.rest(0.2, 5);
    EXPECT_NEAR(rest.estimator().estimate(), 0.1, 1e-5);
    rest.rest(0.2, 5);
    EXPECT_NEAR(rest.estimator().estimate(), 0.2, 1e-5);
}

// The S011 sequence: boot rest at -0.015 m, flights, PX4 Land onto conductor 4
// (the vehicle rests 2.30 m up, disarmed, no cable target, no latch).
TEST(GroundAltitudeEstimator, ARestOnAConductorAfterAFlightIsNotGround) {
    Rest rest;
    rest.rest(-0.015, 40);
    rest.fly(11.2);
    EXPECT_EQ(rest.rest(2.29, 60, 3.15, 18.6), GroundAltitudeOutcome::HeldElevated);
    EXPECT_NEAR(rest.estimator().estimate(), -0.015, 1e-5);
    EXPECT_NEAR(rest.estimator().held_rise_m(), 2.305, 1e-5);
    // The staging target of S011 (z 1.617 m) is 1.63 m above that ground:
    // admitted against minimum_target_altitude 0.5 m.
    EXPECT_GE(1.617 - rest.estimator().estimate(), 0.5);
    // The next take-off and refusal still name the held rest.
    rest.fly(4.77);
    const std::string description = rest.describe();
    EXPECT_NE(description.find("learned resting disarmed"), std::string::npos) << description;
    EXPECT_NE(description.find("not learned"), std::string::npos) << description;
    EXPECT_NE(description.find("(3.15, 18.60, 2.29)"), std::string::npos) << description;
    EXPECT_NE(description.find("after a flight"), std::string::npos) << description;
}

TEST(GroundAltitudeEstimator, ALandingWithinTheRiseLimitIsLearned) {
    Rest rest;
    rest.rest(0.0);
    rest.fly();
    // Sloped terrain: 0.6 m higher than the take-off point.
    EXPECT_EQ(rest.rest(0.6, 10), GroundAltitudeOutcome::Learned);
    EXPECT_NEAR(rest.estimator().estimate(), 0.6, 1e-5);
}

TEST(GroundAltitudeEstimator, ALowerRestIsAlwaysGround) {
    // Launched from a platform 1.5 m up; the vehicle cannot rest below the terrain.
    Rest rest;
    rest.rest(1.5);
    rest.fly();
    EXPECT_EQ(rest.rest(0.0, 10), GroundAltitudeOutcome::Learned);
    EXPECT_NEAR(rest.estimator().estimate(), 0.0, 1e-5);
}

TEST(GroundAltitudeEstimator, CarriedByHandItLearnsEveryRest) {
    // Disarmed throughout: no flight, so a higher put-down spot is learned.
    Rest rest;
    rest.rest(0.0);
    EXPECT_EQ(rest.rest(3.0, 10), GroundAltitudeOutcome::Learned);
    EXPECT_NEAR(rest.estimator().estimate(), 3.0, 1e-5);
}

TEST(GroundAltitudeEstimator, PutDownFromAHeldRestItLearnsAgain) {
    Rest rest;
    rest.rest(0.0);
    rest.fly();
    EXPECT_EQ(rest.rest(2.3, 10), GroundAltitudeOutcome::HeldElevated);
    // Lifted off the structure and set down on the ground, still disarmed.
    EXPECT_EQ(rest.rest(0.05, 10), GroundAltitudeOutcome::Learned);
    EXPECT_NEAR(rest.estimator().estimate(), 0.05, 1e-5);
    EXPECT_EQ(rest.describe().find("not learned"), std::string::npos) << rest.describe();
}

TEST(GroundAltitudeEstimator, NeverLearnsOnTheCable) {
    Rest rest;
    rest.rest(0.0);
    rest.fly(9.0);
    // Cable landing: target set, latched, on the cable; also after a mission
    // exit cleared the target while the latch holds.
    EXPECT_EQ(rest.observe(0, 0, 9.0, false, true, true, true), GroundAltitudeOutcome::HeldOnCable);
    EXPECT_EQ(rest.observe(0, 0, 9.0, false, false, true, false), GroundAltitudeOutcome::HeldOnCable);
    EXPECT_EQ(rest.observe(0, 0, 9.0, false, false, false, true), GroundAltitudeOutcome::HeldOnCable);
    EXPECT_NEAR(rest.estimator().estimate(), 0.0, 1e-5);
    EXPECT_NE(rest.describe().find("on the cable"), std::string::npos) << rest.describe();
}

TEST(GroundAltitudeEstimator, ARestartOnTheCableKeepsTheDefault) {
    // Core restarted while the vehicle is latched on a conductor: the first
    // rest is on the cable and is not learned.
    Rest rest;
    EXPECT_EQ(rest.observe(0, 0, 9.0, false, false, true, false), GroundAltitudeOutcome::HeldOnCable);
    EXPECT_FALSE(rest.estimator().learned());
    EXPECT_DOUBLE_EQ(rest.estimator().estimate(), 0.0);
}

TEST(GroundAltitudeEstimator, ARiseLimitOfZeroLearnsEveryRestOffTheCable) {
    Rest rest(0.0);
    rest.rest(0.0);
    rest.fly();
    EXPECT_EQ(rest.rest(2.3, 10), GroundAltitudeOutcome::Learned);
    EXPECT_NEAR(rest.estimator().estimate(), 2.3, 1e-5);
}

TEST(GroundAltitudeEstimator, TheRiseLimitIsReadAtEachSample) {
    Rest rest;
    rest.rest(0.0);
    rest.fly();
    EXPECT_EQ(rest.rest(2.3, 5), GroundAltitudeOutcome::HeldElevated);
    rest.config().max_rise_m = 3.0;
    EXPECT_EQ(rest.rest(2.3, 10), GroundAltitudeOutcome::Learned);
    EXPECT_NEAR(rest.estimator().estimate(), 2.3, 1e-5);
}

TEST(GroundAltitudeEstimator, OutcomeEdgesAreReportedOncePerRest) {
    Rest rest;
    rest.observe(0, 0, 0.0);
    EXPECT_TRUE(rest.estimator().outcome_changed());
    rest.observe(0, 0, 0.0);
    EXPECT_FALSE(rest.estimator().outcome_changed());
    rest.fly();
    rest.observe(0, 0, 2.3);
    EXPECT_TRUE(rest.estimator().outcome_changed());
    rest.observe(0, 0, 2.3);
    EXPECT_FALSE(rest.estimator().outcome_changed());
}

TEST(GroundAltitudeEstimator, TheDescriptionCarriesTheAge) {
    Rest rest;
    rest.rest(0.0, 1);
    rest.wait(12300ms);
    const std::string description = rest.describe();
    EXPECT_NE(description.find("ground estimate 0.000 m"), std::string::npos) << description;
    EXPECT_NE(description.find("last sample 12.3 s ago"), std::string::npos) << description;
}
