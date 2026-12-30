cmake_minimum_required(VERSION 3.8)
project(sim)

set(SIM_RENODE_ROOT "" CACHE PATH "Renode 1.17.0 portable installation with client library")

# C++ runtime, suites and offline tools; Python supplies ROS launch glue.
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(GTest REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(ros_gz_bridge REQUIRED)
find_package(dji_serial_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(TinyXML2 REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
find_package(realsense2_camera_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_math_vendor REQUIRED)
find_package(gz-math REQUIRED)

add_library(sim_rviz_tf SHARED src/rviz_tf.cpp)
target_compile_features(sim_rviz_tf PRIVATE cxx_std_17)
target_link_libraries(sim_rviz_tf rviz_default_plugins::rviz_default_plugins)
ament_target_dependencies(sim_rviz_tf pluginlib tf2_ros)
pluginlib_export_plugin_description_file(rviz_common rviz/tf_plugin.xml)
install(TARGETS sim_rviz_tf LIBRARY DESTINATION lib)

add_executable(sim_rviz src/rviz_main.cpp)
set_target_properties(sim_rviz PROPERTIES OUTPUT_NAME rviz2)
target_compile_features(sim_rviz PRIVATE cxx_std_17)
target_link_libraries(sim_rviz rviz_common::rviz_common)
ament_target_dependencies(sim_rviz rclcpp)
install(TARGETS sim_rviz DESTINATION lib/${PROJECT_NAME})

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../firmware/MCBV3/MCB-project/src/hosted/mapping_control.hpp")
  add_executable(mmm_suite test/mcb/mmm_suite.cpp src/process.cpp)
  target_compile_features(mmm_suite PUBLIC cxx_std_17)
  target_compile_definitions(mmm_suite PRIVATE MCB_HOSTED)
  target_include_directories(mmm_suite PRIVATE include
    "${CMAKE_CURRENT_SOURCE_DIR}/../firmware/MCBV3/MCB-project/src")
  target_link_libraries(mmm_suite mcb_protocol util GTest::gtest nlohmann_json::nlohmann_json)
  ament_target_dependencies(mmm_suite rclcpp geometry_msgs nav_msgs sensor_msgs dji_serial_bridge tf2_ros)
  install(TARGETS mmm_suite DESTINATION lib/${PROJECT_NAME})
endif()

# The no-MCB benches plan aim with the firmware's own pure planner, compiled
# from the checkout (never copied); without it these targets and tests skip.
set(MCB_AIM_PLANNER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../firmware/MCBV3/MCB-project/src/subsystems/jetson")
set(MCB_INDEXER_DIR "${MCB_AIM_PLANNER_DIR}/../indexer")
if(EXISTS "${MCB_AIM_PLANNER_DIR}/AimPlanner.cpp" AND EXISTS "${MCB_INDEXER_DIR}/LauncherHeat.hpp")
  add_library(mcb_aim STATIC src/mcb_aim.cpp "${MCB_AIM_PLANNER_DIR}/AimPlanner.cpp")
  set_target_properties(mcb_aim PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_compile_features(mcb_aim PUBLIC cxx_std_17)
  target_include_directories(mcb_aim PUBLIC include "${MCB_AIM_PLANNER_DIR}" "${MCB_INDEXER_DIR}")
  add_executable(mcb_aim_standin src/mcb_aim_standin.cpp)
  target_compile_features(mcb_aim_standin PUBLIC cxx_std_17)
  target_link_libraries(mcb_aim_standin mcb_aim)
  ament_target_dependencies(mcb_aim_standin
    rclcpp dji_serial_bridge geometry_msgs std_msgs)
  install(TARGETS mcb_aim_standin DESTINATION lib/${PROJECT_NAME})
endif()

install(PROGRAMS scripts/onnx_armor_inference.py DESTINATION lib/${PROJECT_NAME})

add_executable(bench_world src/bench_world.cpp)
target_compile_features(bench_world PUBLIC cxx_std_17)
target_link_libraries(bench_world Eigen3::Eigen panel_renderer)
ament_target_dependencies(bench_world
  rclcpp dji_serial_bridge geometry_msgs nav_msgs rosgraph_msgs sensor_msgs std_msgs std_srvs realsense2_camera_msgs tf2_msgs
  tf2_ros visualization_msgs)
install(TARGETS bench_world DESTINATION lib/${PROJECT_NAME})

# The tracking bench's normal_model:=node runs roi_depth_node's own solver, compiled
# from the checkout (never copied); without it that model refuses to start.
set(PLATE_POSE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../Realsense_ROI_Depth_Rectifier/src")
if(EXISTS "${PLATE_POSE_DIR}/plate_pose.cpp")
  find_package(OpenCV REQUIRED COMPONENTS core calib3d)
  add_library(plate_normal STATIC src/plate_normal.cpp "${PLATE_POSE_DIR}/plate_pose.cpp")
  target_compile_features(plate_normal PUBLIC cxx_std_17)
  target_include_directories(plate_normal PUBLIC include
    PRIVATE "${PLATE_POSE_DIR}" ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(plate_normal PUBLIC Eigen3::Eigen PRIVATE ${OpenCV_LIBS})
  target_link_libraries(bench_world plate_normal)
  target_compile_definitions(bench_world PRIVATE SIM_HAVE_PLATE_POSE)
endif()

add_library(panel_renderer STATIC src/panel_renderer.cpp)
target_compile_features(panel_renderer PUBLIC cxx_std_17)
target_include_directories(panel_renderer PUBLIC include)
target_link_libraries(panel_renderer PUBLIC Eigen3::Eigen)
install(TARGETS panel_renderer ARCHIVE DESTINATION lib)

add_library(cv_head_aim_core src/cv_head_aim_core.cpp)
target_compile_features(cv_head_aim_core PUBLIC cxx_std_17)
target_include_directories(cv_head_aim_core PUBLIC include)
target_link_libraries(cv_head_aim_core Eigen3::Eigen)
install(TARGETS cv_head_aim_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

add_library(mcb_protocol src/mcb_protocol.cpp)
set_target_properties(mcb_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(mcb_protocol PUBLIC cxx_std_17)
target_include_directories(mcb_protocol PUBLIC include)
install(TARGETS mcb_protocol
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(SIM_RENODE_ROOT)
  find_package(Threads REQUIRED)
  add_library(mcb_renode_api STATIC IMPORTED)
  set_target_properties(mcb_renode_api PROPERTIES
    IMPORTED_LOCATION "${SIM_RENODE_ROOT}/client-build/librenode_api.a"
    INTERFACE_INCLUDE_DIRECTORIES "${SIM_RENODE_ROOT}/tools/external_control_client/include")
  add_executable(mcb_type_c src/mcb_type_c.cpp src/process.cpp)
  target_compile_features(mcb_type_c PUBLIC cxx_std_17)
  target_compile_definitions(mcb_type_c PRIVATE SIM_RENODE_ROOT="${SIM_RENODE_ROOT}")
  target_include_directories(mcb_type_c PRIVATE include)
  target_link_libraries(mcb_type_c mcb_protocol mcb_renode_api Threads::Threads util ${CMAKE_DL_LIBS})
  ament_target_dependencies(mcb_type_c ament_index_cpp)
  install(TARGETS mcb_type_c DESTINATION lib/${PROJECT_NAME})
  add_executable(mcb_renode_connection_suite test/mcb/mcb_renode_connection_suite.cpp src/process.cpp)
  target_compile_features(mcb_renode_connection_suite PUBLIC cxx_std_17)
  target_compile_definitions(mcb_renode_connection_suite PRIVATE
    SIM_RENODE_ROOT="${SIM_RENODE_ROOT}" SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_include_directories(mcb_renode_connection_suite PRIVATE include)
  target_link_libraries(mcb_renode_connection_suite mcb_protocol mcb_renode_api Threads::Threads util
    ${CMAKE_DL_LIBS} GTest::gtest)
  install(TARGETS mcb_renode_connection_suite DESTINATION lib/${PROJECT_NAME})
endif()

add_library(combat src/combat.cpp src/field_geometry.cpp src/field_clearance.cpp)
target_compile_features(combat PUBLIC cxx_std_17)
target_include_directories(combat PUBLIC include)
target_link_libraries(combat Eigen3::Eigen tinyxml2::tinyxml2 yaml-cpp)
install(TARGETS combat
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

add_library(combat_visuals src/combat_visuals.cpp)
target_compile_features(combat_visuals PUBLIC cxx_std_17)
target_link_libraries(combat_visuals PUBLIC combat gz-msgs::core PRIVATE gz-transport::core)
install(TARGETS combat_visuals
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

add_library(pose_history src/pose_history.cpp)
target_compile_features(pose_history PUBLIC cxx_std_17)
target_include_directories(pose_history PUBLIC include)
target_link_libraries(pose_history PUBLIC combat Eigen3::Eigen gz-msgs::core)
install(TARGETS pose_history
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

add_library(suite_support src/suite_timing.cpp src/process.cpp src/match_scenario.cpp)
target_compile_features(suite_support PUBLIC cxx_std_17)
target_include_directories(suite_support PUBLIC include)
target_link_libraries(suite_support ${CMAKE_DL_LIBS})

add_executable(display_probe src/display_probe.cpp)
target_compile_features(display_probe PUBLIC cxx_std_17)
target_link_libraries(display_probe suite_support)
install(TARGETS display_probe DESTINATION lib/${PROJECT_NAME})

add_executable(gz_bridge src/gz_bridge.cpp)
target_compile_features(gz_bridge PUBLIC cxx_std_17)
target_link_libraries(gz_bridge gz-transport::core gz-msgs::core)
ament_target_dependencies(gz_bridge rclcpp ros_gz_bridge)
install(TARGETS gz_bridge DESTINATION lib/${PROJECT_NAME})

add_executable(guarded_exec src/guarded_exec.cpp)
target_compile_features(guarded_exec PUBLIC cxx_std_17)
target_link_libraries(guarded_exec suite_support)
install(TARGETS guarded_exec DESTINATION lib/${PROJECT_NAME})

foreach(tool check_bench_log compare_runs estimation_limits shot_floors rviz_to_foxglove rf2o_quality)
  add_executable(${tool} tools/${tool}.cpp)
  target_compile_features(${tool} PUBLIC cxx_std_17)
  target_include_directories(${tool} PRIVATE include)
  target_link_libraries(${tool} nlohmann_json::nlohmann_json)
  if("${tool}" STREQUAL "rviz_to_foxglove")
    target_link_libraries(${tool} yaml-cpp)
    ament_target_dependencies(${tool} ament_index_cpp)
  elseif("${tool}" STREQUAL "rf2o_quality")
    ament_target_dependencies(${tool} rclcpp diagnostic_msgs)
  endif()
  install(TARGETS ${tool} DESTINATION lib/${PROJECT_NAME})
endforeach()

foreach(suite shot_hit estimation e2e)
  if("${suite}" STREQUAL "shot_hit" AND NOT TARGET mcb_aim)
    continue()
  endif()
  if("${suite}" STREQUAL "e2e")
    add_executable(${suite}_suite test/e2e/e2e_suite.cpp test/e2e/e2e_harness.cpp)
  else()
    add_executable(${suite}_suite test/cv/${suite}_suite.cpp)
  endif()
  target_compile_features(${suite}_suite PUBLIC cxx_std_17)
  target_include_directories(${suite}_suite PRIVATE include)
  target_link_libraries(${suite}_suite suite_support combat cv_head_aim_core
    GTest::gtest Eigen3::Eigen nlohmann_json::nlohmann_json tinyxml2::tinyxml2
    gz-transport::core gz-msgs::core)
  if("${suite}" STREQUAL "e2e")
    target_link_libraries(${suite}_suite pose_history combat_visuals)
  endif()
  if("${suite}" STREQUAL "shot_hit")
    target_link_libraries(${suite}_suite mcb_aim)
  endif()
  ament_target_dependencies(${suite}_suite
    rclcpp rcl_interfaces nav_msgs std_msgs std_srvs visualization_msgs dji_serial_bridge
    diagnostic_msgs geometry_msgs tf2_ros ament_index_cpp)
  install(TARGETS ${suite}_suite DESTINATION lib/${PROJECT_NAME})
endforeach()

add_executable(route_suite test/e2e/route_suite.cpp test/e2e/e2e_harness.cpp)
target_compile_features(route_suite PUBLIC cxx_std_17)
target_include_directories(route_suite PRIVATE include)
target_link_libraries(route_suite suite_support combat cv_head_aim_core pose_history
  combat_visuals GTest::gtest Eigen3::Eigen nlohmann_json::nlohmann_json tinyxml2::tinyxml2
  gz-transport::core gz-msgs::core yaml-cpp)
ament_target_dependencies(route_suite
  rclcpp rcl_interfaces nav_msgs std_msgs std_srvs visualization_msgs dji_serial_bridge
  diagnostic_msgs geometry_msgs tf2_ros ament_index_cpp)
install(TARGETS route_suite DESTINATION lib/${PROJECT_NAME})

foreach(node target_driver point_shooter target_state_truth target_state_markers e2e_map_view head_slider_relay sim_clock)
  add_executable(${node} src/${node}.cpp)
  target_compile_features(${node} PUBLIC cxx_std_17)
  if("${node}" STREQUAL "target_driver")
    target_include_directories(${node} PRIVATE include)
    ament_target_dependencies(${node} rclcpp nav_msgs)
  elseif("${node}" STREQUAL "point_shooter")
    target_include_directories(${node} PRIVATE include)
    ament_target_dependencies(${node} builtin_interfaces dji_serial_bridge geometry_msgs nav_msgs rclcpp tf2_ros)
  elseif("${node}" STREQUAL "target_state_truth")
    target_include_directories(${node} PRIVATE include)
    ament_target_dependencies(${node} dji_serial_bridge nav_msgs rclcpp)
  elseif("${node}" STREQUAL "target_state_markers")
    ament_target_dependencies(${node} dji_serial_bridge geometry_msgs rclcpp visualization_msgs)
  elseif("${node}" STREQUAL "e2e_map_view")
    ament_target_dependencies(${node} rclcpp nav_msgs)
  elseif("${node}" STREQUAL "sim_clock")
    ament_target_dependencies(${node} rclcpp rosgraph_msgs rosidl_typesupport_introspection_cpp std_msgs)
  else()
    ament_target_dependencies(${node} rclcpp)
  endif()
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()

add_executable(localization_view src/localization_view.cpp)
target_compile_features(localization_view PRIVATE cxx_std_17)
target_include_directories(localization_view PRIVATE include)
ament_target_dependencies(localization_view
  geometry_msgs nav_msgs nav2_map_server rclcpp tf2_ros visualization_msgs)
install(TARGETS localization_view DESTINATION lib/${PROJECT_NAME})

add_executable(lidar_scan src/lidar_scan.cpp)
target_compile_features(lidar_scan PUBLIC cxx_std_17)
target_include_directories(lidar_scan PRIVATE include)
ament_target_dependencies(lidar_scan rclcpp sensor_msgs)
install(TARGETS lidar_scan DESTINATION lib/${PROJECT_NAME})

add_executable(localization_suite test/localization/localization_suite.cpp)
target_compile_features(localization_suite PUBLIC cxx_std_17)
target_include_directories(localization_suite PRIVATE include)
target_link_libraries(localization_suite suite_support combat GTest::gtest Eigen3::Eigen
  gz-transport::core gz-msgs::core)
ament_target_dependencies(localization_suite ament_index_cpp rclcpp diagnostic_msgs
  dji_serial_bridge geometry_msgs nav_msgs sensor_msgs rcl_interfaces std_msgs std_srvs tf2_ros)
install(TARGETS localization_suite DESTINATION lib/${PROJECT_NAME})

add_executable(cv_head_aim src/cv_head_aim.cpp)
target_compile_features(cv_head_aim PUBLIC cxx_std_17)
target_include_directories(cv_head_aim PRIVATE include)
target_link_libraries(cv_head_aim cv_head_aim_core)
ament_target_dependencies(cv_head_aim
  dji_serial_bridge geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs tf2_ros)
install(TARGETS cv_head_aim DESTINATION lib/${PROJECT_NAME})

add_executable(wasd_teleop src/wasd_teleop.cpp)
target_compile_features(wasd_teleop PUBLIC cxx_std_17)
ament_target_dependencies(wasd_teleop geometry_msgs rclcpp)
install(TARGETS wasd_teleop DESTINATION lib/${PROJECT_NAME})

add_executable(latch_holder src/latch_holder.cpp)
target_compile_features(latch_holder PUBLIC cxx_std_17)
ament_target_dependencies(latch_holder nav_msgs rclcpp std_msgs tf2_msgs)
install(TARGETS latch_holder DESTINATION lib/${PROJECT_NAME})

add_executable(actor_driver src/actor_driver.cpp)
target_compile_features(actor_driver PUBLIC cxx_std_17)
target_include_directories(actor_driver PRIVATE include)
target_link_libraries(actor_driver gz-transport::core gz-msgs::core)
ament_target_dependencies(actor_driver nav_msgs rclcpp ros_gz_interfaces)
install(TARGETS actor_driver DESTINATION lib/${PROJECT_NAME})

add_executable(opponent_driver src/opponent_driver.cpp)
target_compile_features(opponent_driver PUBLIC cxx_std_17)
target_include_directories(opponent_driver PRIVATE include)
target_link_libraries(opponent_driver suite_support gz-transport::core gz-msgs::core tinyxml2::tinyxml2)
ament_target_dependencies(opponent_driver ament_index_cpp nav_msgs rclcpp)
install(TARGETS opponent_driver DESTINATION lib/${PROJECT_NAME})

add_executable(robot_spawn_ready src/robot_spawn_ready.cpp)
target_compile_features(robot_spawn_ready PUBLIC cxx_std_17)
target_include_directories(robot_spawn_ready PRIVATE include)
target_link_libraries(robot_spawn_ready gz-transport::core gz-msgs::core)
ament_target_dependencies(robot_spawn_ready rclcpp std_msgs)
install(TARGETS robot_spawn_ready DESTINATION lib/${PROJECT_NAME})

add_executable(startup_barrier src/startup_barrier.cpp)
target_compile_features(startup_barrier PUBLIC cxx_std_17)
target_include_directories(startup_barrier PRIVATE include)
ament_target_dependencies(startup_barrier rclcpp std_msgs)
install(TARGETS startup_barrier DESTINATION lib/${PROJECT_NAME})

add_executable(scan_odom_gate src/scan_odom_gate.cpp)
target_compile_features(scan_odom_gate PUBLIC cxx_std_17)
target_include_directories(scan_odom_gate PRIVATE include)
ament_target_dependencies(scan_odom_gate rclcpp std_msgs nav_msgs diagnostic_msgs)
install(TARGETS scan_odom_gate DESTINATION lib/${PROJECT_NAME})

add_executable(pose_consumed src/pose_consumed.cpp)
target_compile_features(pose_consumed PUBLIC cxx_std_17)
ament_target_dependencies(pose_consumed
  rclcpp rcl_interfaces std_msgs nav_msgs tf2_ros dji_serial_bridge)
install(TARGETS pose_consumed DESTINATION lib/${PROJECT_NAME})

add_executable(initial_pose_setter src/initial_pose_setter.cpp)
target_compile_features(initial_pose_setter PUBLIC cxx_std_17)
ament_target_dependencies(initial_pose_setter rclcpp geometry_msgs)
install(TARGETS initial_pose_setter DESTINATION lib/${PROJECT_NAME})

add_executable(match_environment src/match_environment.cpp)
target_compile_features(match_environment PUBLIC cxx_std_17)
target_link_libraries(match_environment
  Eigen3::Eigen combat combat_visuals cv_head_aim_core suite_support gz-transport::core gz-msgs::core)
ament_target_dependencies(match_environment
  ament_index_cpp diagnostic_msgs geometry_msgs nav_msgs rcl_interfaces rclcpp std_msgs urdf)
install(TARGETS match_environment DESTINATION lib/${PROJECT_NAME})

find_package(gz_common_vendor REQUIRED)
find_package(gz-common REQUIRED COMPONENTS graphics)
add_executable(referee_hud src/referee_hud.cpp)
target_compile_features(referee_hud PUBLIC cxx_std_17)
target_link_libraries(referee_hud Eigen3::Eigen combat suite_support
  gz-common::graphics gz-transport::core gz-msgs::core)
ament_target_dependencies(referee_hud ament_index_cpp diagnostic_msgs rclcpp)
install(TARGETS referee_hud DESTINATION lib/${PROJECT_NAME})

# The team look's armor faces (README.md#team-look): each role's sticker, else its number.
add_executable(armor_face_texture tools/armor_face_texture.cpp)
target_compile_features(armor_face_texture PRIVATE cxx_std_17)
target_include_directories(armor_face_texture PRIVATE include)
target_link_libraries(armor_face_texture Eigen3::Eigen gz-common::graphics)
set(ARMOR_FACES)
foreach(face "sentry;rm2026_fig5_sentry;7" "standard;rm2026_fig3_standard_3;3")
  list(GET face 0 role)
  list(GET face 1 icon)
  list(GET face 2 number)
  set(icon ${CMAKE_CURRENT_SOURCE_DIR}/urdf/sentry_v2/textures/${icon}.png)
  set(out ${CMAKE_CURRENT_BINARY_DIR}/textures/armor_face_${role}.png)
  set(depends armor_face_texture)
  if(EXISTS ${icon})
    list(APPEND depends ${icon})
  endif()
  add_custom_command(OUTPUT ${out}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/textures
    COMMAND armor_face_texture ${icon} ${number} ${out}
    DEPENDS ${depends})
  list(APPEND ARMOR_FACES ${out})
endforeach()
add_custom_target(armor_face ALL DEPENDS ${ARMOR_FACES})
install(FILES ${ARMOR_FACES} DESTINATION share/${PROJECT_NAME}/urdf/sentry_v2/textures)

add_executable(pose_emulator src/pose_emulator.cpp)
target_compile_features(pose_emulator PUBLIC cxx_std_17)
target_include_directories(pose_emulator PRIVATE include)
target_link_libraries(pose_emulator gz-transport::core gz-msgs::core)
ament_target_dependencies(pose_emulator
  dji_serial_bridge nav_msgs rclcpp sensor_msgs std_srvs)
install(TARGETS pose_emulator DESTINATION lib/${PROJECT_NAME})

add_executable(auto_explore src/auto_explore.cpp)
target_compile_features(auto_explore PUBLIC cxx_std_17)
target_include_directories(auto_explore PRIVATE include)
target_link_libraries(auto_explore gz-transport::core gz-msgs::core)
ament_target_dependencies(auto_explore rclcpp)
install(TARGETS auto_explore DESTINATION lib/${PROJECT_NAME})

add_executable(cv_target_emulator src/cv_target_emulator.cpp)
target_compile_features(cv_target_emulator PUBLIC cxx_std_17)
target_include_directories(cv_target_emulator PRIVATE include)
target_link_libraries(cv_target_emulator Eigen3::Eigen)
ament_target_dependencies(cv_target_emulator
  dji_serial_bridge geometry_msgs nav_msgs rclcpp sensor_msgs visualization_msgs)
install(TARGETS cv_target_emulator DESTINATION lib/${PROJECT_NAME})

# A component, so it can share the camera's container with roi_depth_node.
add_library(depth_camera_emulator SHARED src/depth_camera_emulator.cpp)
target_compile_features(depth_camera_emulator PUBLIC cxx_std_17)
target_include_directories(depth_camera_emulator PRIVATE include)
ament_target_dependencies(depth_camera_emulator
  rclcpp rclcpp_components realsense2_camera_msgs sensor_msgs)
rclcpp_components_register_node(depth_camera_emulator
  PLUGIN "sim::DepthCameraEmulator"
  EXECUTABLE depth_camera_emulator_node)
install(TARGETS depth_camera_emulator
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

# The camera chain's stand-in for the match test: panels from gz truth.
add_library(detector_standin SHARED src/detector_standin.cpp)
target_compile_features(detector_standin PUBLIC cxx_std_17)
target_include_directories(detector_standin PRIVATE include)
target_link_libraries(detector_standin Eigen3::Eigen gz-transport::core gz-msgs::core)
ament_target_dependencies(detector_standin
  diagnostic_msgs dji_serial_bridge geometry_msgs rclcpp rclcpp_components rosgraph_msgs
  std_msgs urdf)
rclcpp_components_register_node(detector_standin
  PLUGIN "sim::DetectorStandin"
  EXECUTABLE detector_standin_node)
install(TARGETS detector_standin
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

# The gz sim server (`gz sim -s`) with signals taken off gz's async handler.
add_executable(gz_server src/gz_server.cpp)
target_compile_features(gz_server PUBLIC cxx_std_17)
target_link_libraries(gz_server gz-sim::core)
install(TARGETS gz_server DESTINATION lib/${PROJECT_NAME})

# A gz system on each opponent: moves it along its path every physics step.
add_library(opponent_mover SHARED src/opponent_mover.cpp)
target_compile_features(opponent_mover PUBLIC cxx_std_17)
target_link_libraries(opponent_mover
  gz-sim::core gz-plugin::register gz-transport::core gz-msgs::core)
install(TARGETS opponent_mover LIBRARY DESTINATION lib)

add_library(mcb_firmware_system SHARED src/mcb_firmware_system.cpp)
add_executable(mcb_ready src/mcb_ready.cpp)
target_compile_features(mcb_ready PUBLIC cxx_std_17)
target_include_directories(mcb_ready PRIVATE include)
target_link_libraries(mcb_ready mcb_protocol)
install(TARGETS mcb_ready DESTINATION lib/${PROJECT_NAME})
target_compile_features(mcb_firmware_system PUBLIC cxx_std_17)
target_include_directories(mcb_firmware_system PRIVATE include)
target_link_libraries(mcb_firmware_system mcb_protocol util gz-sim::core gz-plugin::register
  gz-transport::core gz-msgs::core)
ament_target_dependencies(mcb_firmware_system rclcpp rcl_interfaces geometry_msgs std_msgs sensor_msgs rosgraph_msgs ament_index_cpp dji_serial_bridge)
add_executable(mcb_physics_suite test/mcb/mcb_physics_suite.cpp)
target_compile_features(mcb_physics_suite PUBLIC cxx_std_17)
target_link_libraries(mcb_physics_suite suite_support mcb_protocol util GTest::gtest)
target_include_directories(mcb_physics_suite PRIVATE include)
target_compile_definitions(mcb_physics_suite PRIVATE SIM_MCB_SYSTEM="$<TARGET_FILE:mcb_firmware_system>"
  SIM_GZ_SERVER="$<TARGET_FILE:gz_server>")
ament_target_dependencies(mcb_physics_suite rclcpp sensor_msgs)
install(TARGETS mcb_physics_suite DESTINATION lib/${PROJECT_NAME})
install(TARGETS mcb_firmware_system LIBRARY DESTINATION lib)

add_library(lockstep_gate SHARED src/lockstep_gate.cpp)
target_compile_features(lockstep_gate PUBLIC cxx_std_17)
target_link_libraries(lockstep_gate
  gz-sim::core gz-plugin::register gz-transport::core gz-msgs::core)
install(TARGETS lockstep_gate LIBRARY DESTINATION lib)
# gz GUI plugin for recordings; gz finds it on GZ_GUI_PLUGIN_PATH (sim.launch.py).
find_package(gz_gui_vendor REQUIRED)
find_package(gz-gui REQUIRED)
find_package(gz_rendering_vendor REQUIRED)
find_package(gz-rendering REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Quick)
add_library(FollowCamera SHARED src/gui/FollowCamera.cpp src/gui/FollowCamera.qrc)
set_target_properties(FollowCamera PROPERTIES AUTOMOC ON AUTORCC ON)
target_compile_features(FollowCamera PRIVATE cxx_std_17)
target_include_directories(FollowCamera PRIVATE include)
target_link_libraries(FollowCamera gz-gui::gz-gui gz-rendering::gz-rendering
  gz-plugin::register gz-transport::core gz-msgs::core Qt5::Core Qt5::Quick)
install(TARGETS FollowCamera LIBRARY DESTINATION lib/${PROJECT_NAME}/gui)
add_executable(lockstep_coordinator src/lockstep_coordinator.cpp)
target_compile_features(lockstep_coordinator PUBLIC cxx_std_17)
target_include_directories(lockstep_coordinator PRIVATE include)
target_link_libraries(lockstep_coordinator gz-transport::core gz-msgs::core)
ament_target_dependencies(lockstep_coordinator rclcpp diagnostic_msgs std_msgs)
install(TARGETS lockstep_coordinator DESTINATION lib/${PROJECT_NAME})

# On-demand transport/physics checks; registered colcon tests launch no gz.
add_executable(lockstep_suite test/lockstep/lockstep_suite.cpp)
target_compile_features(lockstep_suite PUBLIC cxx_std_17)
target_include_directories(lockstep_suite PRIVATE include)
target_compile_definitions(lockstep_suite PRIVATE SIM_LOCKSTEP_GATE="$<TARGET_FILE:lockstep_gate>"
  SIM_GZ_SERVER="$<TARGET_FILE:gz_server>")
target_link_libraries(lockstep_suite suite_support GTest::gtest gz-transport::core gz-msgs::core)
ament_target_dependencies(lockstep_suite rclcpp diagnostic_msgs std_msgs)
install(TARGETS lockstep_suite DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch urdf meshes world rviz foxglove renode DESTINATION share/${PROJECT_NAME}
  PATTERN "cad" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # The image's pip anyio ships a pytest plugin that breaks apt pytest 6.2.5,
  # which fails ament's `pytest --version` probe; setup.cfg disables it for
  # the run itself, and its [tool:pytest] deselects the integration suites.
  set(ENV{PYTEST_ADDOPTS} "-p no:anyio")
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_pytest_test(test_compare_runs test/test_compare_runs.py TIMEOUT 30
    ENV "SIM_COMPARE_RUNS=$<TARGET_FILE:compare_runs>" "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_pytest_test(test_estimation_limits test/test_estimation_limits.py TIMEOUT 30
    ENV "SIM_ESTIMATION_LIMITS=$<TARGET_FILE:estimation_limits>" "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_gtest(test_detector_standin test/cpp/test_detector_standin.cpp TIMEOUT 60)
  find_package(class_loader REQUIRED)
  target_compile_definitions(test_detector_standin PRIVATE DETECTOR_LIBRARY="$<TARGET_FILE:detector_standin>")
  add_dependencies(test_detector_standin detector_standin)
  target_link_libraries(test_detector_standin gz-transport::core gz-msgs::core)
  ament_target_dependencies(test_detector_standin
    class_loader diagnostic_msgs dji_serial_bridge rclcpp rclcpp_components rosgraph_msgs std_msgs)
  ament_add_gtest(test_lidar_scan test/cpp/test_lidar_scan.cpp)
  target_include_directories(test_lidar_scan PRIVATE include)
  target_compile_definitions(test_lidar_scan PRIVATE SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_lidar_scan tinyxml2::tinyxml2)
  ament_target_dependencies(test_lidar_scan sensor_msgs)
  ament_add_gtest(test_depth_mm test/cpp/test_depth_mm.cpp)
  target_include_directories(test_depth_mm PRIVATE include)
  find_package(ZLIB REQUIRED)
  ament_add_gtest(test_panel_renderer test/test_panel_renderer.cpp)
  target_link_libraries(test_panel_renderer panel_renderer ZLIB::ZLIB)
  ament_add_gtest(test_panel_view test/cpp/test_panel_view.cpp)
  target_include_directories(test_panel_view PRIVATE include)
  target_link_libraries(test_panel_view Eigen3::Eigen)
  ament_add_gtest(test_normal_noise_model test/cpp/test_normal_noise_model.cpp)
  target_include_directories(test_normal_noise_model PRIVATE include)
  target_link_libraries(test_normal_noise_model Eigen3::Eigen)
  if(TARGET plate_normal)
    ament_add_gtest(test_plate_normal test/cpp/test_plate_normal.cpp)
    target_link_libraries(test_plate_normal plate_normal)
  endif()
  ament_add_pytest_test(sim_tracking_bench_inputs test/test_tracking_bench_inputs.py TIMEOUT 30
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_gtest(test_follow_camera test/cpp/test_follow_camera.cpp)
  target_include_directories(test_follow_camera PRIVATE include)
  target_link_libraries(test_follow_camera gz-math::gz-math)
  ament_add_gtest(test_cv_head_aim test/cpp/test_cv_head_aim.cpp)
  target_include_directories(test_cv_head_aim PRIVATE include)
  target_link_libraries(test_cv_head_aim cv_head_aim_core Eigen3::Eigen)
  if(TARGET mcb_aim)
    ament_add_gtest(test_mcb_aim test/cpp/test_mcb_aim.cpp)
    target_link_libraries(test_mcb_aim mcb_aim Eigen3::Eigen)
    target_compile_definitions(test_mcb_aim PRIVATE SIM_FIRMWARE_JETSON_DIR="${MCB_AIM_PLANNER_DIR}")
  endif()
  ament_add_gtest(test_mcb_protocol test/cpp/test_mcb_protocol.cpp)
  ament_add_gtest(test_uart_frame_assembler test/cpp/test_uart_frame_assembler.cpp)
  target_include_directories(test_uart_frame_assembler PRIVATE include)
  target_link_libraries(test_uart_frame_assembler mcb_protocol)
  ament_add_gtest(test_uart_relay test/cpp/test_uart_relay.cpp)
  target_include_directories(test_uart_relay PRIVATE include)
  target_link_libraries(test_uart_relay mcb_protocol util)
  ament_add_gtest(test_uart_wire test/cpp/test_uart_wire.cpp)
  target_include_directories(test_uart_wire PRIVATE include)
  ament_add_gtest(test_mcb_motor test/cpp/test_mcb_motor.cpp)
  target_include_directories(test_mcb_motor PRIVATE include)
  set(MCB_GIMBAL_CONSTANTS
    "${CMAKE_CURRENT_SOURCE_DIR}/../firmware/MCBV3/MCB-project/src/subsystems/gimbal/GimbalSubsystemConstants.hpp")
  if(EXISTS "${MCB_GIMBAL_CONSTANTS}")
    target_compile_definitions(test_mcb_motor PRIVATE SIM_FIRMWARE_GIMBAL_CONSTANTS="${MCB_GIMBAL_CONSTANTS}")
  endif()
  target_link_libraries(test_mcb_protocol mcb_protocol)
  ament_add_gtest(test_combat test/cpp/test_combat.cpp)
  target_include_directories(test_combat PRIVATE include)
  target_link_libraries(test_combat combat Eigen3::Eigen)
  ament_add_gtest(test_field_clearance test/cpp/test_field_clearance.cpp)
  target_compile_definitions(test_field_clearance PRIVATE
    SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_field_clearance combat Eigen3::Eigen)
  ament_add_gtest(test_cv_bench test/cpp/test_cv_bench.cpp)
  target_include_directories(test_cv_bench PRIVATE include)
  ament_target_dependencies(test_cv_bench rclcpp)
  target_compile_definitions(test_cv_bench PRIVATE SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_cv_bench Eigen3::Eigen nlohmann_json::nlohmann_json tinyxml2::tinyxml2)
  target_link_libraries(test_cv_bench cv_head_aim_core)
  ament_add_gtest(test_planned_goals test/cpp/test_planned_goals.cpp)
  target_include_directories(test_planned_goals PRIVATE include)
  target_link_libraries(test_planned_goals Eigen3::Eigen)
  ament_add_gtest(test_mcb_pty_link test/cpp/test_mcb_pty_link.cpp)
  target_include_directories(test_mcb_pty_link PRIVATE include)
  ament_add_gtest(test_mcb_firmware test/cpp/test_mcb_firmware.cpp)
  target_include_directories(test_mcb_firmware PRIVATE include)
  target_link_libraries(test_mcb_firmware mcb_protocol util)
  # Chicken mode: hosted firmware in gz holds world pitch on a pitching chassis.
  ament_add_gtest(mcb_chicken_suite test/mcb/mcb_chicken_suite.cpp TIMEOUT 180)
  target_link_libraries(mcb_chicken_suite suite_support mcb_protocol util
    gz-transport::core gz-msgs::core gz-sim::core)
  target_compile_definitions(mcb_chicken_suite PRIVATE
    SIM_MCB_SYSTEM="$<TARGET_FILE:mcb_firmware_system>" SIM_GZ_SERVER="$<TARGET_FILE:gz_server>")
  ament_target_dependencies(mcb_chicken_suite rclcpp sensor_msgs)
  ament_add_gtest(test_suite_timing test/cpp/test_suite_timing.cpp)
  target_link_libraries(test_suite_timing suite_support)
  ament_add_gtest(test_aim_progress test/cpp/test_aim_progress.cpp)
  target_include_directories(test_aim_progress PRIVATE include)
  if(TARGET mcb_aim)
    ament_add_gtest(test_shot_sampler test/cpp/test_shot_sampler.cpp)
    target_include_directories(test_shot_sampler PRIVATE include)
    target_link_libraries(test_shot_sampler mcb_aim Eigen3::Eigen nlohmann_json::nlohmann_json)
    ament_target_dependencies(test_shot_sampler
      rclcpp rcl_interfaces geometry_msgs nav_msgs rosgraph_msgs std_msgs visualization_msgs)
  endif()
  ament_add_gtest(test_sim_clock test/cpp/test_sim_clock.cpp)
  add_dependencies(test_sim_clock sim_clock)
  target_compile_definitions(test_sim_clock PRIVATE SIM_CLOCK_EXE="$<TARGET_FILE:sim_clock>")
  target_link_libraries(test_sim_clock suite_support)
  ament_target_dependencies(test_sim_clock rclcpp rosgraph_msgs std_msgs)
  ament_add_gtest(test_suite_node test/cpp/test_suite_node.cpp)
  target_include_directories(test_suite_node PRIVATE include)
  ament_target_dependencies(test_suite_node rclcpp rcl_interfaces rosgraph_msgs)
  ament_add_gtest(test_startup_barrier test/cpp/test_startup_barrier.cpp TIMEOUT 60)
  add_dependencies(test_startup_barrier startup_barrier)
  target_include_directories(test_startup_barrier PRIVATE include)
  target_compile_definitions(test_startup_barrier PRIVATE
    STARTUP_BARRIER_EXE="$<TARGET_FILE:startup_barrier>")
  target_link_libraries(test_startup_barrier suite_support)
  ament_target_dependencies(test_startup_barrier rclcpp std_msgs)
  ament_add_gtest(test_e2e_referee test/cpp/test_e2e_referee.cpp test/e2e/e2e_harness.cpp)
  add_dependencies(test_e2e_referee e2e_suite display_probe)
  target_compile_definitions(test_e2e_referee PRIVATE
    SIM_E2E_EXECUTABLE="$<TARGET_FILE:e2e_suite>"
    SIM_DISPLAY_PROBE="$<TARGET_FILE:display_probe>")
  target_compile_features(test_e2e_referee PUBLIC cxx_std_17)
  target_include_directories(test_e2e_referee PRIVATE include)
  target_link_libraries(test_e2e_referee suite_support combat cv_head_aim_core pose_history combat_visuals
    Eigen3::Eigen nlohmann_json::nlohmann_json tinyxml2::tinyxml2
    gz-transport::core gz-msgs::core)
  ament_target_dependencies(test_e2e_referee
    rclcpp rcl_interfaces nav_msgs std_msgs visualization_msgs dji_serial_bridge
    diagnostic_msgs tf2_ros ament_index_cpp)
  ament_add_gtest(test_opponent_mover test/cpp/test_opponent_mover.cpp TIMEOUT 60)
  target_compile_features(test_opponent_mover PRIVATE cxx_std_17)
  target_link_libraries(test_opponent_mover
    gz-sim::core gz-plugin::register gz-transport::core gz-msgs::core)
  ament_add_gtest(test_match_environment_lockstep
    test/cpp/test_match_environment_lockstep.cpp TIMEOUT 90)
  add_dependencies(test_match_environment_lockstep match_environment)
  target_compile_definitions(test_match_environment_lockstep PRIVATE
    MATCH_ENVIRONMENT_EXE="$<TARGET_FILE:match_environment>")
  target_link_libraries(test_match_environment_lockstep suite_support
    gz-transport::core gz-msgs::core)
  ament_target_dependencies(test_match_environment_lockstep rclcpp nav_msgs rosgraph_msgs std_msgs)
  ament_add_gtest(test_pose_consumed_boot test/cpp/test_pose_consumed_boot.cpp TIMEOUT 60)
  add_dependencies(test_pose_consumed_boot pose_consumed)
  target_compile_definitions(test_pose_consumed_boot PRIVATE
    POSE_CONSUMED_EXE="$<TARGET_FILE:pose_consumed>")
  target_link_libraries(test_pose_consumed_boot suite_support)
  ament_target_dependencies(test_pose_consumed_boot
    rclcpp nav_msgs rosgraph_msgs std_msgs dji_serial_bridge)
  ament_add_gtest(test_bench_world_pacing test/cpp/test_bench_world_pacing.cpp TIMEOUT 90)
  add_dependencies(test_bench_world_pacing bench_world)
  target_compile_definitions(test_bench_world_pacing PRIVATE
    BENCH_WORLD_EXE="$<TARGET_FILE:bench_world>")
  target_link_libraries(test_bench_world_pacing suite_support)
  ament_target_dependencies(test_bench_world_pacing
    rclcpp rosgraph_msgs std_msgs std_srvs)
  ament_add_gtest(test_bench_world_normals test/cpp/test_bench_world_normals.cpp TIMEOUT 120)
  add_dependencies(test_bench_world_normals bench_world)
  target_compile_definitions(test_bench_world_normals PRIVATE
    BENCH_WORLD_EXE="$<TARGET_FILE:bench_world>" $<$<TARGET_EXISTS:plate_normal>:SIM_HAVE_PLATE_POSE>)
  target_link_libraries(test_bench_world_normals suite_support)
  ament_target_dependencies(test_bench_world_normals rclcpp dji_serial_bridge)
  ament_add_gtest(test_scan_schedule test/cpp/test_scan_schedule.cpp TIMEOUT 90)
  add_dependencies(test_scan_schedule scan_odom_gate)
  target_compile_definitions(test_scan_schedule PRIVATE
    SCAN_ODOM_GATE_EXE="$<TARGET_FILE:scan_odom_gate>")
  target_link_libraries(test_scan_schedule suite_support)
  ament_target_dependencies(test_scan_schedule
    rclcpp diagnostic_msgs nav_msgs rosgraph_msgs std_msgs)
  ament_add_gtest(test_clock_bridge test/cpp/test_clock_bridge.cpp TIMEOUT 90)
  target_link_libraries(test_clock_bridge suite_support gz-transport::core gz-msgs::core)
  ament_target_dependencies(test_clock_bridge rclcpp rosgraph_msgs)
  # The mover is compiled in, so the sanitizer sees its members.
  ament_add_gtest(test_opponent_mover_teardown test/cpp/test_opponent_mover_teardown.cpp TIMEOUT 120
    ENV "ASAN_OPTIONS=detect_leaks=0")
  target_compile_features(test_opponent_mover_teardown PRIVATE cxx_std_17)
  target_compile_options(test_opponent_mover_teardown PRIVATE -fsanitize=address)
  target_link_options(test_opponent_mover_teardown PRIVATE -fsanitize=address)
  target_link_libraries(test_opponent_mover_teardown
    gz-sim::core gz-plugin::register gz-transport::core gz-msgs::core)
  ament_add_gtest(test_lockstep_gate_teardown test/cpp/test_lockstep_gate_teardown.cpp TIMEOUT 120
    ENV "ASAN_OPTIONS=detect_leaks=0")
  target_compile_features(test_lockstep_gate_teardown PRIVATE cxx_std_17)
  target_compile_options(test_lockstep_gate_teardown PRIVATE -fsanitize=address)
  target_link_options(test_lockstep_gate_teardown PRIVATE -fsanitize=address)
  target_link_libraries(test_lockstep_gate_teardown
    gz-sim::core gz-plugin::register gz-transport::core gz-msgs::core)
  ament_add_gtest(test_combat_visuals test/cpp/test_combat_visuals.cpp)
  target_link_libraries(test_combat_visuals combat_visuals gz-transport::core)
  ament_add_gtest(test_pose_emulator_jerk test/cpp/test_pose_emulator_jerk.cpp TIMEOUT 90)
  add_dependencies(test_pose_emulator_jerk pose_emulator)
  target_compile_definitions(test_pose_emulator_jerk PRIVATE
    POSE_EMULATOR_EXE="$<TARGET_FILE:pose_emulator>")
  target_link_libraries(test_pose_emulator_jerk suite_support
    gz-transport::core gz-msgs::core)
  ament_target_dependencies(test_pose_emulator_jerk
    rclcpp dji_serial_bridge nav_msgs std_srvs)
  ament_add_gtest(test_referee_hud test/cpp/test_referee_hud.cpp)
  target_include_directories(test_referee_hud PRIVATE include)
  target_link_libraries(test_referee_hud combat suite_support Eigen3::Eigen)
  ament_add_gtest(test_team_look test/cpp/test_team_look.cpp TIMEOUT 120)
  add_dependencies(test_team_look armor_face armor_face_texture)
  target_compile_definitions(test_team_look PRIVATE SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    SIM_TEXTURE_DIR="${CMAKE_CURRENT_BINARY_DIR}/textures"
    SIM_ARMOR_FACE_TEXTURE="$<TARGET_FILE:armor_face_texture>")
  target_link_libraries(test_team_look suite_support tinyxml2::tinyxml2)
  ament_add_gtest(test_lidar_visibility test/cpp/test_lidar_visibility.cpp TIMEOUT 60)
  target_compile_definitions(test_lidar_visibility PRIVATE
    SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_lidar_visibility suite_support combat tinyxml2::tinyxml2)
  ament_add_gtest(test_cv_target_emulator test/cpp/test_cv_target_emulator.cpp TIMEOUT 60)
  add_dependencies(test_cv_target_emulator cv_target_emulator)
  target_compile_definitions(test_cv_target_emulator PRIVATE
    CV_TARGET_EMULATOR_EXE="$<TARGET_FILE:cv_target_emulator>")
  target_link_libraries(test_cv_target_emulator suite_support)
  ament_target_dependencies(test_cv_target_emulator
    rclcpp dji_serial_bridge nav_msgs sensor_msgs)
  ament_add_gtest(test_match_routes test/cpp/test_match_routes.cpp)
  target_compile_definitions(test_match_routes PRIVATE SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_match_routes suite_support combat tinyxml2::tinyxml2)
  find_package(rosbag2_cpp REQUIRED)
  ament_add_gtest(test_mcb_debug_bag test/cpp/test_mcb_debug_bag.cpp TIMEOUT 90)
  target_compile_definitions(test_mcb_debug_bag PRIVATE SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_mcb_debug_bag suite_support mcb_protocol util)
  ament_target_dependencies(test_mcb_debug_bag rclcpp dji_serial_bridge rosbag2_cpp)
  ament_add_gtest(test_mcb_bridge_pty test/cpp/test_mcb_bridge_pty.cpp)
  target_compile_definitions(test_mcb_bridge_pty PRIVATE SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_mcb_bridge_pty suite_support mcb_protocol util)
  ament_target_dependencies(test_mcb_bridge_pty rclcpp dji_serial_bridge geometry_msgs)
  ament_add_gtest(test_suite_exit test/cpp/test_suite_exit.cpp)
  target_compile_definitions(test_suite_exit PRIVATE SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    SIM_CHECK_BENCH_LOG="$<TARGET_FILE:check_bench_log>")
  target_link_libraries(test_suite_exit suite_support)
  ament_add_gtest(test_foxglove_layouts test/cpp/test_foxglove_layouts.cpp)
  target_compile_definitions(test_foxglove_layouts PRIVATE SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    SIM_RVIZ_TO_FOXGLOVE="$<TARGET_FILE:rviz_to_foxglove>")
  target_link_libraries(test_foxglove_layouts suite_support)
  ament_add_gtest(test_target_odometry test/cpp/test_target_odometry.cpp)
  target_include_directories(test_target_odometry PRIVATE include)
  ament_target_dependencies(test_target_odometry builtin_interfaces dji_serial_bridge nav_msgs)
  ament_add_gtest(test_drift_score test/cpp/test_drift_score.cpp)
  target_include_directories(test_drift_score PRIVATE include)
  ament_add_gtest(test_pose_history test/cpp/test_pose_history.cpp)
  target_include_directories(test_pose_history PRIVATE include)
  target_link_libraries(test_pose_history pose_history Eigen3::Eigen)
  # Real gz server on the paused field plus the opponent_driver executable.
  ament_add_gtest(test_keyed_noise test/cpp/test_keyed_noise.cpp TIMEOUT 30)
  target_include_directories(test_keyed_noise PRIVATE include)

  ament_add_gtest(test_opponent_startup test/cpp/test_opponent_startup.cpp TIMEOUT 1500)
  add_dependencies(test_opponent_startup opponent_driver gz_server)
  target_compile_definitions(test_opponent_startup PRIVATE
    SIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    OPPONENT_DRIVER_EXE="$<TARGET_FILE:opponent_driver>"
    SIM_GZ_SERVER="$<TARGET_FILE:gz_server>")
  target_link_libraries(test_opponent_startup suite_support gz-transport::core gz-msgs::core)
  ament_target_dependencies(test_opponent_startup rclcpp std_msgs)
  ament_add_pytest_test(sim_image_estimation test/test_image_estimation.py TIMEOUT 1500
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_pytest_test(sim_image_bench_depth test/test_image_bench_depth.py TIMEOUT 90
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_pytest_test(sim_world_spawn test/test_world_spawn.py TIMEOUT 120
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_pytest_test(sim_onnx_armor test/test_onnx_armor_inference.py TIMEOUT 120
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_pytest_test(sim_e2e_launch_args test/test_e2e_launch_args.py TIMEOUT 120
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_pytest_test(sim_mcb_launch_args test/test_mcb_launch_args.py TIMEOUT 60
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_pytest_test(sim_localization_launch_args test/test_localization_launch_args.py TIMEOUT 60
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_pytest_test(sim_planning_map test/test_planning_map.py TIMEOUT 120
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  if(TARGET mcb_aim_standin)
    ament_add_pytest_test(sim_estimation_interrupt test/test_estimation_interrupt.py TIMEOUT 60
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
      ENV "PYTEST_ADDOPTS=-p no:anyio")
  endif()
  ament_add_pytest_test(sim_dds_switch test/test_dds_switch.py TIMEOUT 60
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_pytest_test(sim_run_mcb_firmware test/test_run_mcb_firmware.py TIMEOUT 60
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_pytest_test(sim_record_e2e test/test_record_e2e.py TIMEOUT 60
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  ament_add_pytest_test(sim_suite_summary test/test_suite_summary.py TIMEOUT 60
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio" "SIM_CHECK_BENCH_LOG=$<TARGET_FILE:check_bench_log>")
  foreach(lint copyright flake8 pep257)
    ament_add_pytest_test(sim_${lint} test/test_${lint}.py TIMEOUT 120
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
      ENV "PYTEST_ADDOPTS=-p no:anyio")
  endforeach()
endif()

ament_package()
