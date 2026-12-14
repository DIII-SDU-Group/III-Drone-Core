#pragma once

#include <unistd.h>

#include <cstdlib>

#include <rclcpp/rclcpp.hpp>

namespace iii_drone_test {

/**
 * rclcpp::init for Core tests, in a ROS domain of their own.
 *
 * Under ctest, test/ros_domain_isolated_runner.py has already chosen a free
 * domain. Run directly, a test binary would inherit the shell's
 * ROS_DOMAIN_ID, which is 0 in the devcontainer: the SIM's domain. Its
 * fixtures use the production names (/control/maneuver_controller/...), so
 * the live maneuver controller's reference stream reached them
 * (TrackedObjectSuccessKeepsFallbackForExplicitHover failed 3 of 6 direct
 * runs beside a running SIM, 0 of 18 in a domain of its own).
 */
inline void IsolatedInit(int argc = 0, char const * const * argv = nullptr) {
    rclcpp::InitOptions options;
    if (std::getenv("III_ROS_TEST_DOMAIN_ISOLATED") == nullptr) {
        setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
        // 150..229: clear of 0, the live stack domains (42, 74), the
        // visualization domain (43) and the runner's 1..100.
        options.set_domain_id(150 + static_cast<size_t>(getpid()) % 80);
    }
    rclcpp::init(argc, argv, options);
}

}  // namespace iii_drone_test
