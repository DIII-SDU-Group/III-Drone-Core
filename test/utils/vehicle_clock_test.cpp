// utils::VehicleNow: simulation time under use_sim_time, else the steady clock.

#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include <rcl/time.h>
#include <rclcpp/clock.hpp>

#include <iii_drone_core/utils/vehicle_clock.hpp>

using iii_drone::utils::VehicleNow;

TEST(VehicleClockTest, WithoutSimTimeItIsTheSteadyClock)
{
    rclcpp::Clock clock(RCL_ROS_TIME);
    const auto before = std::chrono::steady_clock::now();
    const auto now = VehicleNow(clock);
    const auto after = std::chrono::steady_clock::now();
    EXPECT_LE(before, now);
    EXPECT_LE(now, after);

    rclcpp::Clock system(RCL_SYSTEM_TIME);
    const auto system_now = VehicleNow(system);
    EXPECT_LE(after, system_now);
    EXPECT_LE(system_now, std::chrono::steady_clock::now());
}

TEST(VehicleClockTest, UnderSimTimeItIsTheSimulationTimeAndStandsStillWithIt)
{
    rclcpp::Clock clock(RCL_ROS_TIME);
    ASSERT_EQ(rcl_enable_ros_time_override(clock.get_clock_handle()), RCL_RET_OK);
    ASSERT_EQ(rcl_set_ros_time_override(clock.get_clock_handle(), 100'000'000'000LL), RCL_RET_OK);
    const auto first = VehicleNow(clock);
    EXPECT_EQ(std::chrono::duration_cast<std::chrono::nanoseconds>(first.time_since_epoch()).count(),
              100'000'000'000LL);
    // Wall time passes, the simulation does not: no age accrues.
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(VehicleNow(clock), first);
    // 0.3 s of simulation: an age of 0.3 s.
    ASSERT_EQ(rcl_set_ros_time_override(clock.get_clock_handle(), 100'300'000'000LL), RCL_RET_OK);
    EXPECT_DOUBLE_EQ(std::chrono::duration<double>(VehicleNow(clock) - first).count(), 0.3);
}
