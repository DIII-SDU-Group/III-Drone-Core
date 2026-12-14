cmake_minimum_required(VERSION 3.8)
project(iii_drone_core)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# The runtime (SIM, HIL and the Pi's cross-build) is a Debug build, and GCC's
# default for it is -O0. Unoptimized, the nodes' own code (the rclcpp, Eigen
# and std templates instantiated here, the executor, the adapters) cost about
# as much CPU as the DDS traffic they handle: on 2026-12-14 the Pi's idle
# started stack took 42 % of its four cores, led by the mission executor and
# the maneuver controller (docs/build-and-environments.md). Debug builds keep
# their debug info and assertions (no NDEBUG) and are optimized: -O2, frame
# pointers kept for profiling (perf), and -ffp-contract=off so floating-point
# results stay those of the unoptimized build (no fused multiply-add on the
# Pi's ARM64).
option(III_DRONE_OPTIMIZE_DEBUG
  "Optimize Debug builds (-O2, debug info and assertions kept)" ON)
if(III_DRONE_OPTIMIZE_DEBUG AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(
    "$<$<AND:$<CONFIG:Debug>,$<COMPILE_LANGUAGE:CXX>>:-O2>"
    "$<$<AND:$<CONFIG:Debug>,$<COMPILE_LANGUAGE:CXX>>:-fno-omit-frame-pointer>"
    "$<$<AND:$<CONFIG:Debug>,$<COMPILE_LANGUAGE:CXX>>:-ffp-contract=off>"
  )
endif()

if(NOT DEFINED CMAKE_SUPPRESS_DEVELOPER_WARNINGS)
     set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE INTERNAL "No dev warnings")
endif()

include(CTest)

# Includes and link:
set(III_DRONE_INCLUDE_DIRS
  "${PROJECT_SOURCE_DIR}/include/"
)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclpy REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(iii_drone_interfaces REQUIRED)
find_package(magnetic_charger_gripper_interfaces REQUIRED)
find_package(iii_drone_configuration REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(fastcdr REQUIRED)
find_package(fastrtps REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)

set(dependencies
  rclcpp
  rclcpp_lifecycle
  rclcpp_action
  rclcpp_components
  Eigen3
  sensor_msgs
  px4_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  OpenCV
  cv_bridge
  image_transport
  iii_drone_interfaces
  magnetic_charger_gripper_interfaces
  iii_drone_configuration
)

# Library files:
set(III_DRONE_LIBRARY_HEADERS
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/math.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/types.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/timestamp.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/atomic.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/history.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/token.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/runtime_profile.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/opti_track_pose_relay.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/opti_track_body_alignment.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/opti_track_calibration_file.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/perception/single_line.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/perception/powerline.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/perception/body_exclusion_filter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/perception/powerline_estimate.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/perception/powerline_direction.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/perception/hough_transformer.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/state.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/reference.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/reference_trajectory.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/kinematic_stop_trajectory.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/cable_clearance.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/cable_aware_trajectory_planner.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/straight_path_cable_guard.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/ground_altitude_estimator.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/trajectory_generator_client.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/trajectory_interpolator.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/waypoint_path_planner.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/combined_drone_awareness_handler.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/maneuver.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/maneuver_types.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/maneuver_queue.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/maneuver_scheduler.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/maneuver_reference_safety_guard.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/maneuver_reference_startup_policy.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/maneuver_reference_stream_guard.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/maneuver_server.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/hover_maneuver_server.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/hover_by_object_maneuver_server.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/hover_on_cable_maneuver_server.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/fly_to_position_maneuver_server.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/stored_powerline_overview_reader.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/follow_waypoint_path_maneuver_server.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/cable_aware_fly_to_position_maneuver_server.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/terminal_tracking_hold.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/transit_following_error_guard.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/fly_to_object_maneuver_server.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/cable_landing_maneuver_server.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/cable_takeoff_maneuver_server.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/reference_callback_token.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/maneuver_request_identity.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/consumer_release_description.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/maneuver_profile_policy.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver/maneuver_reference_client.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/single_line_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/projection_plane_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/powerline_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/point_cloud_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/state_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/reference_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/reference_trajectory_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/gripper_status_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/target_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/maneuver_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/combined_drone_awareness_adapter.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/px4/trajectory_setpoint_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/px4/vehicle_odometry_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/px4/vehicle_global_position_adapter.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/adapters/px4/vehicle_status_adapter.hpp"

)

set(III_DRONE_LIBRARY_SOURCES
  "${PROJECT_SOURCE_DIR}/src/utils/math.cpp"
  "${PROJECT_SOURCE_DIR}/src/utils/types.cpp"
  "${PROJECT_SOURCE_DIR}/src/utils/timestamp.cpp"
  "${PROJECT_SOURCE_DIR}/src/utils/runtime_profile.cpp"
  "${PROJECT_SOURCE_DIR}/src/utils/opti_track_pose_relay.cpp"
  "${PROJECT_SOURCE_DIR}/src/utils/opti_track_body_alignment.cpp"
  "${PROJECT_SOURCE_DIR}/src/utils/opti_track_calibration_file.cpp"

  "${PROJECT_SOURCE_DIR}/src/perception/single_line.cpp"
  "${PROJECT_SOURCE_DIR}/src/perception/powerline.cpp"
  "${PROJECT_SOURCE_DIR}/src/perception/body_exclusion_filter.cpp"
  "${PROJECT_SOURCE_DIR}/src/perception/powerline_direction.cpp"
  "${PROJECT_SOURCE_DIR}/src/perception/hough_transformer.cpp"

  "${PROJECT_SOURCE_DIR}/src/control/state.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/reference.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/reference_trajectory.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/kinematic_stop_trajectory.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/terminal_position_tracking_controller.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/cable_aware_trajectory_planner.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/straight_path_cable_guard.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/ground_altitude_estimator.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/trajectory_generator_client.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/trajectory_interpolator.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/waypoint_path_planner.cpp"

  "${PROJECT_SOURCE_DIR}/src/control/combined_drone_awareness_handler.cpp"

  "${PROJECT_SOURCE_DIR}/src/control/maneuver/maneuver.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/maneuver_types.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/maneuver_queue.cpp"

  "${PROJECT_SOURCE_DIR}/src/control/maneuver/maneuver_scheduler.cpp"

  "${PROJECT_SOURCE_DIR}/src/control/maneuver/maneuver_reference_safety_guard.cpp"

  "${PROJECT_SOURCE_DIR}/src/control/maneuver/maneuver_server.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/hover_maneuver_server.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/hover_by_object_maneuver_server.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/hover_on_cable_maneuver_server.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/fly_to_position_maneuver_server.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/stored_powerline_overview_reader.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/follow_waypoint_path_maneuver_server.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/cable_aware_fly_to_position_maneuver_server.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/terminal_tracking_hold.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/transit_following_error_guard.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/goal_rejection_reason.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/object_tracking_session.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/fly_to_object_maneuver_server.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/cable_landing_maneuver_server.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/cable_landing_latch_phase.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/cable_takeoff_maneuver_server.cpp"

  "${PROJECT_SOURCE_DIR}/src/control/maneuver/maneuver_reference_client.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/maneuver_request_identity.cpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver/maneuver_profile_policy.cpp"

  "${PROJECT_SOURCE_DIR}/src/adapters/single_line_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/projection_plane_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/powerline_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/point_cloud_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/state_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/reference_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/reference_trajectory_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/gripper_status_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/target_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/maneuver_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/combined_drone_awareness_adapter.cpp"

  "${PROJECT_SOURCE_DIR}/src/adapters/px4/trajectory_setpoint_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/px4/vehicle_odometry_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/px4/vehicle_global_position_adapter.cpp"
  "${PROJECT_SOURCE_DIR}/src/adapters/px4/vehicle_status_adapter.cpp"

)

# The runtime (SIM, HIL and the Pi's cross-build) is a Debug build. The
# cable-aware A* planner is Eigen-heavy search code that runs about 100 times
# slower unoptimized: the recorded worst case took 2.9 s per plan on one
# workstation core at -O0 and 0.03 s at -O2 (N84, 2026-12-12).
option(III_DRONE_OPTIMIZE_CONTROL_KERNELS
  "Optimize the bounded trajectory planner, the cable-aware planner and stop kernels in Debug builds" ON)
if(III_DRONE_OPTIMIZE_CONTROL_KERNELS AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set_property(SOURCE
    "${PROJECT_SOURCE_DIR}/src/control/trajectory_interpolator.cpp"
    "${PROJECT_SOURCE_DIR}/src/control/kinematic_stop_trajectory.cpp"
    "${PROJECT_SOURCE_DIR}/src/control/cable_aware_trajectory_planner.cpp"
    APPEND PROPERTY COMPILE_OPTIONS "$<$<CONFIG:Debug>:-O2>"
  )
endif()

include_directories(
  ${III_DRONE_INCLUDE_DIRS}
)

# III-Drone-Lib:
add_library(iii_drone_lib 
  SHARED
  ${III_DRONE_LIBRARY_HEADERS}
  ${III_DRONE_LIBRARY_SOURCES}
)

target_include_directories(iii_drone_lib
  PUBLIC
  ${III_DRONE_INCLUDE_DIRS}
)
ament_target_dependencies(iii_drone_lib
  ${dependencies}
)

ament_export_libraries(iii_drone_lib)
ament_export_include_directories(include)

install(TARGETS iii_drone_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

# Executables:
function(custom_cpp_target target_name target_sources)
  # Loop over optional arguments and add to target sources:
  foreach(arg ${ARGN})
    list(APPEND target_sources "${arg}")
  endforeach()

  # Print target sources:
  message(STATUS "Target sources for ${target_name}:")
  foreach(source ${target_sources})
    message(STATUS "  ${source}")
  endforeach()

  add_executable(${target_name}
    "${target_sources}"
  )

  add_dependencies(${target_name}
    iii_drone_lib
  )

  target_include_directories(${target_name}
    PUBLIC
    "${III_DRONE_INCLUDE_DIRS}"
  )

  target_link_libraries(${target_name}
    iii_drone_lib
  )

  ament_target_dependencies(${target_name}
    ${dependencies}
  )

  target_link_libraries(${target_name} "${cpp_typesupport_target}")

  install(TARGETS ${target_name}
    DESTINATION lib/${PROJECT_NAME}
  )

endfunction()

# Drone frame broadcaster:
custom_cpp_target(drone_frame_broadcaster
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/drone_frame_broadcaster_node/drone_frame_broadcaster_node.hpp"
  "${PROJECT_SOURCE_DIR}/src/utils/drone_frame_broadcaster_node/drone_frame_broadcaster_node.cpp"
)

# OptiTrack pose relay (opti_track profile; a boot-level entity, settings from III_OPTI_TRACK_*):
custom_cpp_target(opti_track_pose_relay
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/utils/opti_track_pose_relay_node/opti_track_pose_relay_node.hpp"
  "${PROJECT_SOURCE_DIR}/src/utils/opti_track_pose_relay_node/opti_track_pose_relay_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/utils/opti_track_pose_relay_node/opti_track_pose_relay_main.cpp"
)
ament_target_dependencies(opti_track_pose_relay diagnostic_msgs std_srvs)

# Hough transformer:
custom_cpp_target(hough_transformer
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/perception/hough_transformer_node/hough_transformer_node.hpp"
  "${PROJECT_SOURCE_DIR}/src/perception/hough_transformer_node/hough_transformer_node.cpp"
)

# PL dir computer:
custom_cpp_target(pl_dir_computer
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/perception/pl_dir_computer_node/pl_dir_computer_node.hpp"
  "${PROJECT_SOURCE_DIR}/src/perception/pl_dir_computer_node/pl_dir_computer_node.cpp"
)

# PL mapper:
custom_cpp_target(pl_mapper
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/perception/pl_mapper_node/pl_mapper_node.hpp"
  "${PROJECT_SOURCE_DIR}/src/perception/pl_mapper_node/pl_mapper_node.cpp"
)

# Trajectory generator:
custom_cpp_target(trajectory_generator
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/trajectory_generator_node/trajectory_generator_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/trajectory_generator_node/trajectory_interpolator_configuration.hpp"
  "${PROJECT_SOURCE_DIR}/src/control/trajectory_generator_node/trajectory_generator_node.cpp"
)

# Maneuver controller:
custom_cpp_target(maneuver_controller
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver_controller_node/maneuver_controller_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver_controller_node/trajectory_generator_client_configuration.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_core/control/maneuver_controller_node/cable_push_configuration.hpp"
  "${PROJECT_SOURCE_DIR}/src/control/maneuver_controller_node/maneuver_controller_node.cpp"
)

# Flight recorder: Supervision's per-flight bag, rosbag2's recorder on the
# events executor (src/utils/flight_recorder/flight_recorder_main.cpp). It
# needs nothing of iii_drone_lib.
find_package(rosbag2_transport REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rcutils REQUIRED)
add_library(flight_recorder_definitions STATIC
  "${PROJECT_SOURCE_DIR}/src/utils/flight_recorder/message_definitions.cpp"
)
target_include_directories(flight_recorder_definitions PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
)
ament_target_dependencies(flight_recorder_definitions ament_index_cpp)
# The per-topic transport-loss report at the end of a recording.
add_library(flight_recorder_transport_loss STATIC
  "${PROJECT_SOURCE_DIR}/src/utils/flight_recorder/transport_loss.cpp"
)
target_include_directories(flight_recorder_transport_loss PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
)
ament_target_dependencies(flight_recorder_transport_loss rcutils)
add_executable(flight_recorder
  "${PROJECT_SOURCE_DIR}/src/utils/flight_recorder/flight_recorder_main.cpp"
)
target_link_libraries(flight_recorder flight_recorder_definitions flight_recorder_transport_loss)
ament_target_dependencies(flight_recorder rclcpp rosbag2_cpp rosbag2_transport)
install(TARGETS flight_recorder
  DESTINATION lib/${PROJECT_NAME}
)

############
# Install ##
############
# Install Python modules (the charger/gripper driver itself is
# magnetic_charger_gripper, src/magnetic-charger-gripper-ros2; III's bench
# interlock for it is iii_drone_core.payload.bench_interlock).
ament_python_install_package(${PROJECT_NAME})

# Export information to downstream packages
ament_export_dependencies(ament_cmake ${dependencies})

# Install header files
install(DIRECTORY 
  "${PROJECT_SOURCE_DIR}/include/"
  DESTINATION include
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if (BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Each test gets its own ROS domain: tests that serve the same services or
  # topics (e.g. /control/trajectory_generator/compute_reference_trajectory)
  # otherwise answer each other when ctest runs them in parallel. Unlike
  # ament_add_ros_isolated_gtest, the runner also isolates when ROS_DOMAIN_ID
  # is inherited (the devcontainer exports ROS_DOMAIN_ID=0) and never picks a
  # live SIM/HIL domain.
  find_package(ament_cmake_ros REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  function(iii_drone_core_add_isolated_gtest target)
    ament_add_gtest("${target}"
      RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/test/ros_domain_isolated_runner.py"
      ${ARGN}
    )
  endfunction()

  ament_add_pytest_test(iii_drone_core_tf_launch_profile_test
    test/test_tf_launch_profile.py
  )

  # The workspace logging lint (docs/logging-conventions.md).
  ament_add_pytest_test(iii_drone_core_logging_lint_test
    test/test_logging_lint.py
  )

  # Only the flight recorder spins rclcpp's EventsExecutor (N96;
  # docs/runtime-launch-and-node-graph.md section 5).
  ament_add_pytest_test(iii_drone_core_executor_rules_test
    test/test_executor_rules.py
  )

  # Lifecycle publishers are checked with is_activated() before publishing.
  ament_add_pytest_test(iii_drone_core_lifecycle_publish_guard_test
    test/test_lifecycle_publish_guard.py
  )

  # III's bench interlock for the charger/gripper driver
  # (magnetic_charger_gripper): the rule, and the driver loading it against a
  # fake board on a pseudo-terminal with Core's awareness and the mission
  # status faked.
  ament_add_pytest_test(iii_drone_core_charger_gripper_bench_interlock_test
    test/payload/test_bench_interlock.py
  )
  ament_add_pytest_test(iii_drone_core_charger_gripper_bench_interlock_integration_test
    test/payload/test_bench_interlock_integration.py
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/test/ros_domain_isolated_runner.py"
    TIMEOUT 180
  )
  # About 95 s on its own: labelled slow, so the FAST suite
  # (run_iii_test_suite.sh --fast, ctest -LE slow) skips it and FULL runs it.
  if(TEST iii_drone_core_charger_gripper_node_integration_test)
    set_property(TEST iii_drone_core_charger_gripper_node_integration_test APPEND PROPERTY LABELS slow)
  endif()

  iii_drone_core_add_isolated_gtest(iii_drone_core_history_test
    test/utils/history_test.cpp
  )

  # The flight recorder's message definitions for the types rosbag2 leaves empty.
  iii_drone_core_add_isolated_gtest(iii_drone_core_flight_recorder_definitions_test
    test/utils/flight_recorder_definitions_test.cpp
  )
  target_link_libraries(iii_drone_core_flight_recorder_definitions_test flight_recorder_definitions)

  # The flight recorder's per-topic transport-loss report.
  iii_drone_core_add_isolated_gtest(iii_drone_core_flight_recorder_transport_loss_test
    test/utils/flight_recorder_transport_loss_test.cpp
  )
  target_link_libraries(iii_drone_core_flight_recorder_transport_loss_test flight_recorder_transport_loss)

  iii_drone_core_add_isolated_gtest(iii_drone_core_callback_lifetime_test
    test/utils/callback_lifetime_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_cable_push_profile_test
    test/control/cable_push_profile_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_gripper_landing_safety_test
    test/control/gripper_landing_safety_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_cable_latch_confirmation_test
    test/control/cable_latch_confirmation_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_hover_thrust_meter_test
    test/control/hover_thrust_meter_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_multi_threaded_executor_test
    test/utils/multi_threaded_executor_test.cpp
    TIMEOUT 120
  )
  # Entities created from a thread other than the one waiting in the executor
  # (N96): serviced in every interleaving, for every executor the stack spins.
  iii_drone_core_add_isolated_gtest(iii_drone_core_executor_entity_wakeup_test
    test/utils/executor_entity_wakeup_test.cpp
    TIMEOUT 300
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_opti_track_pose_relay_test
    test/utils/opti_track_pose_relay_test.cpp
    test/utils/opti_track_calibration_file_test.cpp
    test/utils/opti_track_pose_relay_node_test.cpp
    src/utils/opti_track_pose_relay_node/opti_track_pose_relay_node.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_opti_track_body_alignment_test
    test/utils/opti_track_body_alignment_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_goal_rejection_reason_test
    test/control/goal_rejection_reason_test.cpp
  )

  # ReleaseConsumerControl names its real cause and PX4 state in Core's log.
  iii_drone_core_add_isolated_gtest(iii_drone_core_consumer_release_description_test
    test/control/consumer_release_description_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_math_types_test
    test/utils/math_types_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_sample_decimator_test
    test/utils/sample_decimator_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_timestamp_test
    test/utils/timestamp_test.cpp
  )

  # utils::VehicleNow: simulation time under use_sim_time, else steady.
  iii_drone_core_add_isolated_gtest(iii_drone_core_vehicle_clock_test
    test/utils/vehicle_clock_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_reference_test
    test/control/reference_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_kinematic_stop_trajectory_test
    test/control/kinematic_stop_trajectory_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_maneuver_reference_safety_guard_test
    test/control/maneuver_reference_safety_guard_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_bounded_terminal_position_tracking_test
    test/control/bounded_terminal_position_tracking_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_measured_odometry_snapshot_test
    test/control/measured_odometry_snapshot_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_estimated_position_stop_proof_test
    test/control/estimated_position_stop_proof_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_maneuver_reference_stream_guard_test
    test/control/maneuver_reference_stream_guard_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_maneuver_reference_client_transaction_test
    test/control/maneuver_reference_client_transaction_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_reference_callback_token_test
    test/control/reference_callback_token_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_odometry_ingress_starvation_test
    test/control/odometry_ingress_starvation_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_awareness_recompute_test
    test/control/awareness_recompute_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_drone_location_rest_test
    test/control/drone_location_rest_test.cpp
  )

  # N94: Start/Stop cycles of the maneuver controller's components under CPU
  # load (no hang, no thread left), and the executor-thread stop they use.
  iii_drone_core_add_isolated_gtest(iii_drone_core_lifecycle_restart_test TIMEOUT 600
    test/control/lifecycle_restart_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_executor_thread_test TIMEOUT 400
    test/utils/executor_thread_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_radar_extrinsic_test
    test/perception/radar_extrinsic_test.cpp
  )

  # Several closed-loop cases cover over two minutes of virtual flight in Debug.
  iii_drone_core_add_isolated_gtest(iii_drone_core_trajectory_interpolator_test TIMEOUT 600
    test/control/trajectory_interpolator_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_trajectory_generator_client_test
    test/control/trajectory_generator_client_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_maneuver_controller_configuration_test
    test/control/maneuver_controller_configuration_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_maneuver_profile_policy_test
    test/control/maneuver_profile_policy_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_waypoint_path_planner_test
    test/control/waypoint_path_planner_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_follow_waypoint_path_stop_proof_test
    test/control/follow_waypoint_path_stop_proof_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_parameter_freshness_test
    test/control/parameter_freshness_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_cable_aware_trajectory_planner_test
    test/control/cable_aware_trajectory_planner_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_cable_aware_planning_start_test
    test/control/cable_aware_planning_start_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_straight_path_cable_guard_test
    test/control/straight_path_cable_guard_test.cpp
  )
  iii_drone_core_add_isolated_gtest(iii_drone_core_ground_altitude_estimator_test
    test/control/ground_altitude_estimator_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_transit_following_error_guard_test
    test/control/transit_following_error_guard_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_cable_landing_heading_lock_test
    test/control/cable_landing_heading_lock_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_cable_landing_latch_sequence_test
    test/control/cable_landing_latch_sequence_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_basic_adapters_test
    test/adapters/basic_adapters_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_perception_adapters_test
    test/adapters/perception_adapters_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_hough_transformer_test
    test/perception/hough_transformer_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_powerline_direction_test
    test/perception/powerline_direction_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_powerline_association_test
    test/perception/powerline_association_test.cpp
  )

  iii_drone_core_add_isolated_gtest(iii_drone_core_body_exclusion_filter_test
    test/perception/body_exclusion_filter_test.cpp
  )

  # The object maneuvers' yaw: the perceived cable axis, every update.
  iii_drone_core_add_isolated_gtest(iii_drone_core_cable_axis_yaw_test
    test/control/cable_axis_yaw_test.cpp
  )

  # Object targets: the reference frame never makes the target follow the drone.
  iii_drone_core_add_isolated_gtest(iii_drone_core_object_target_frame_test
    test/control/object_target_frame_test.cpp
  )

  if(TARGET iii_drone_core_callback_lifetime_test)
    target_include_directories(iii_drone_core_callback_lifetime_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
  endif()
  if(TARGET iii_drone_core_cable_push_profile_test)
    target_include_directories(iii_drone_core_cable_push_profile_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
  endif()
  if(TARGET iii_drone_core_gripper_landing_safety_test)
    target_include_directories(iii_drone_core_gripper_landing_safety_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
  endif()
  if(TARGET iii_drone_core_cable_latch_confirmation_test)
    target_include_directories(iii_drone_core_cable_latch_confirmation_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_cable_latch_confirmation_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_cable_latch_confirmation_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_hover_thrust_meter_test)
    target_include_directories(iii_drone_core_hover_thrust_meter_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
  endif()
  if(TARGET iii_drone_core_multi_threaded_executor_test)
    target_include_directories(iii_drone_core_multi_threaded_executor_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    ament_target_dependencies(iii_drone_core_multi_threaded_executor_test rclcpp rclcpp_lifecycle std_msgs)
  endif()
  if(TARGET iii_drone_core_executor_entity_wakeup_test)
    target_include_directories(iii_drone_core_executor_entity_wakeup_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    ament_target_dependencies(iii_drone_core_executor_entity_wakeup_test rclcpp std_msgs std_srvs)
  endif()
  if(TARGET iii_drone_core_history_test)
    target_include_directories(iii_drone_core_history_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_history_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_history_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_opti_track_pose_relay_test)
    target_include_directories(iii_drone_core_opti_track_pose_relay_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_opti_track_pose_relay_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_opti_track_pose_relay_test ${dependencies} diagnostic_msgs std_srvs)
  endif()

  if(TARGET iii_drone_core_goal_rejection_reason_test)
    target_include_directories(iii_drone_core_goal_rejection_reason_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_goal_rejection_reason_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_goal_rejection_reason_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_consumer_release_description_test)
    target_include_directories(iii_drone_core_consumer_release_description_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    ament_target_dependencies(iii_drone_core_consumer_release_description_test iii_drone_interfaces)
  endif()
  if(TARGET iii_drone_core_opti_track_body_alignment_test)
    target_include_directories(iii_drone_core_opti_track_body_alignment_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_opti_track_body_alignment_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_opti_track_body_alignment_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_sample_decimator_test)
    target_include_directories(iii_drone_core_sample_decimator_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
  endif()

  if(TARGET iii_drone_core_math_types_test)
    target_include_directories(iii_drone_core_math_types_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_math_types_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_math_types_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_vehicle_clock_test)
    target_include_directories(iii_drone_core_vehicle_clock_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    ament_target_dependencies(iii_drone_core_vehicle_clock_test rclcpp)
  endif()

  if(TARGET iii_drone_core_timestamp_test)
    target_include_directories(iii_drone_core_timestamp_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_timestamp_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_timestamp_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_reference_test)
    target_include_directories(iii_drone_core_reference_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_reference_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_reference_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_kinematic_stop_trajectory_test)
    target_include_directories(iii_drone_core_kinematic_stop_trajectory_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_kinematic_stop_trajectory_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_kinematic_stop_trajectory_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_maneuver_reference_safety_guard_test)
    target_include_directories(iii_drone_core_maneuver_reference_safety_guard_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_maneuver_reference_safety_guard_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_maneuver_reference_safety_guard_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_bounded_terminal_position_tracking_test)
    target_include_directories(iii_drone_core_bounded_terminal_position_tracking_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_bounded_terminal_position_tracking_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_bounded_terminal_position_tracking_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_measured_odometry_snapshot_test)
    target_include_directories(iii_drone_core_measured_odometry_snapshot_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_measured_odometry_snapshot_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_measured_odometry_snapshot_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_estimated_position_stop_proof_test)
    target_include_directories(iii_drone_core_estimated_position_stop_proof_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_estimated_position_stop_proof_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_estimated_position_stop_proof_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_maneuver_reference_stream_guard_test)
    target_include_directories(iii_drone_core_maneuver_reference_stream_guard_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_maneuver_reference_stream_guard_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_maneuver_reference_stream_guard_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_maneuver_reference_client_transaction_test)
    target_include_directories(iii_drone_core_maneuver_reference_client_transaction_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_maneuver_reference_client_transaction_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_maneuver_reference_client_transaction_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_odometry_ingress_starvation_test)
    target_include_directories(iii_drone_core_odometry_ingress_starvation_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_odometry_ingress_starvation_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_odometry_ingress_starvation_test ${dependencies})
  endif()
  # Real-time logic on wall-clock deadlines (125 Hz publishing through a
  # stall, maneuver handoffs within 2-3 s): labelled timing, so
  # run_iii_test_suite.sh runs them after every other test, alone, instead of
  # under the parallel load (ctest -LE timing, then -L timing).
  foreach(timing_test
      iii_drone_core_odometry_ingress_starvation_test
      iii_drone_core_maneuver_reference_client_transaction_test
      iii_drone_core_cable_aware_planning_start_test
      # These two load every CPU themselves (N94): run alone, after the rest.
      iii_drone_core_lifecycle_restart_test
      iii_drone_core_executor_thread_test)
    if(TEST ${timing_test})
      set_property(TEST ${timing_test} APPEND PROPERTY LABELS timing)
    endif()
  endforeach()
  # The timing stage runs its tests with ctest -j: the two that load every CPU
  # run serially, so the others are not starved beside them (W7 n1216b/c: the
  # transaction test, 28 s alone, passed 60 s beside them).
  foreach(cpu_loading_test
      iii_drone_core_lifecycle_restart_test
      iii_drone_core_executor_thread_test)
    if(TEST ${cpu_loading_test})
      set_property(TEST ${cpu_loading_test} PROPERTY RUN_SERIAL TRUE)
    endif()
  endforeach()
  # About 170 tests in one binary (28 s on an idle host): its ctest limit
  # bounds a hang, not the per-test deadlines inside.
  if(TEST iii_drone_core_maneuver_reference_client_transaction_test)
    set_property(TEST iii_drone_core_maneuver_reference_client_transaction_test PROPERTY TIMEOUT 180)
  endif()
  if(TARGET iii_drone_core_drone_location_rest_test)
    target_include_directories(iii_drone_core_drone_location_rest_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_drone_location_rest_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_drone_location_rest_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_awareness_recompute_test)
    target_include_directories(iii_drone_core_awareness_recompute_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_awareness_recompute_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_awareness_recompute_test ${dependencies})
  endif()
  foreach(lifecycle_test iii_drone_core_lifecycle_restart_test iii_drone_core_executor_thread_test)
    if(TARGET ${lifecycle_test})
      target_include_directories(${lifecycle_test} PRIVATE ${III_DRONE_INCLUDE_DIRS})
      target_link_libraries(${lifecycle_test} iii_drone_lib)
      ament_target_dependencies(${lifecycle_test} ${dependencies})
    endif()
  endforeach()
  if(TARGET iii_drone_core_radar_extrinsic_test)
    target_include_directories(iii_drone_core_radar_extrinsic_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_radar_extrinsic_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_radar_extrinsic_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_reference_callback_token_test)
    target_include_directories(iii_drone_core_reference_callback_token_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_reference_callback_token_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_reference_callback_token_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_trajectory_interpolator_test)
    target_include_directories(iii_drone_core_trajectory_interpolator_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_trajectory_interpolator_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_trajectory_interpolator_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_trajectory_generator_client_test)
    target_include_directories(iii_drone_core_trajectory_generator_client_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_trajectory_generator_client_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_trajectory_generator_client_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_maneuver_controller_configuration_test)
    target_include_directories(iii_drone_core_maneuver_controller_configuration_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_maneuver_controller_configuration_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_maneuver_controller_configuration_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_maneuver_profile_policy_test)
    target_include_directories(iii_drone_core_maneuver_profile_policy_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_maneuver_profile_policy_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_maneuver_profile_policy_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_waypoint_path_planner_test)
    target_include_directories(iii_drone_core_waypoint_path_planner_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_waypoint_path_planner_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_waypoint_path_planner_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_follow_waypoint_path_stop_proof_test)
    target_include_directories(iii_drone_core_follow_waypoint_path_stop_proof_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_follow_waypoint_path_stop_proof_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_follow_waypoint_path_stop_proof_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_parameter_freshness_test)
    target_include_directories(iii_drone_core_parameter_freshness_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_parameter_freshness_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_parameter_freshness_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_transit_following_error_guard_test)
    target_include_directories(iii_drone_core_transit_following_error_guard_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_transit_following_error_guard_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_transit_following_error_guard_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_ground_altitude_estimator_test)
    target_include_directories(iii_drone_core_ground_altitude_estimator_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_ground_altitude_estimator_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_ground_altitude_estimator_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_straight_path_cable_guard_test)
    target_include_directories(iii_drone_core_straight_path_cable_guard_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_straight_path_cable_guard_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_straight_path_cable_guard_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_cable_aware_planning_start_test)
    target_include_directories(iii_drone_core_cable_aware_planning_start_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_cable_aware_planning_start_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_cable_aware_planning_start_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_cable_aware_trajectory_planner_test)
    target_include_directories(iii_drone_core_cable_aware_trajectory_planner_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_cable_aware_trajectory_planner_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_cable_aware_trajectory_planner_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_cable_landing_heading_lock_test)
    target_include_directories(iii_drone_core_cable_landing_heading_lock_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_cable_landing_heading_lock_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_cable_landing_heading_lock_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_cable_landing_latch_sequence_test)
    target_include_directories(iii_drone_core_cable_landing_latch_sequence_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_cable_landing_latch_sequence_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_cable_landing_latch_sequence_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_basic_adapters_test)
    target_include_directories(iii_drone_core_basic_adapters_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_basic_adapters_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_basic_adapters_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_perception_adapters_test)
    target_include_directories(iii_drone_core_perception_adapters_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_perception_adapters_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_perception_adapters_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_hough_transformer_test)
    target_include_directories(iii_drone_core_hough_transformer_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_hough_transformer_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_hough_transformer_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_cable_axis_yaw_test)
    target_include_directories(iii_drone_core_cable_axis_yaw_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
  endif()

  if(TARGET iii_drone_core_object_target_frame_test)
    target_include_directories(iii_drone_core_object_target_frame_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_object_target_frame_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_object_target_frame_test ${dependencies})
  endif()

  if(TARGET iii_drone_core_powerline_direction_test)
    target_include_directories(iii_drone_core_powerline_direction_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_powerline_direction_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_powerline_direction_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_powerline_association_test)
    target_include_directories(iii_drone_core_powerline_association_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_powerline_association_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_powerline_association_test ${dependencies})
  endif()
  if(TARGET iii_drone_core_body_exclusion_filter_test)
    target_include_directories(iii_drone_core_body_exclusion_filter_test PRIVATE ${III_DRONE_INCLUDE_DIRS})
    target_link_libraries(iii_drone_core_body_exclusion_filter_test iii_drone_lib)
    ament_target_dependencies(iii_drone_core_body_exclusion_filter_test ${dependencies})
  endif()

endif()

ament_package()
