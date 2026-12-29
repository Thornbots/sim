#!/usr/bin/env bash
# Build defaults.cpp against this tree's point_to_cv_target and record its output.
set -eo pipefail
source "$(dirname "$0")/env.sh"
source install/setup.bash
pkg=build/thornbots_pkg ros=/opt/ros/jazzy
includes=(-Isrc/thornbots_pkg/include -I$pkg/rosidl_generator_cpp -I/usr/include/eigen3
  -Iinstall/dji_serial_bridge/include/dji_serial_bridge)
for d in $ros/include/*/; do includes+=("-I$d"); done
libs=($pkg/libpoint_to_cv_target_node.a $pkg/libpoint_to_cv_target_core.a)
[ ! -f $pkg/liblidar_tracker_core.a ] || libs+=($pkg/liblidar_tracker_core.a
  $pkg/libthornbots_pkg__rosidl_typesupport_cpp.so)
types=()
for m in rosgraph_msgs std_msgs geometry_msgs tf2_msgs builtin_interfaces statistics_msgs; do
  types+=("-l${m}__rosidl_typesupport_cpp")
done
g++ -std=c++17 -O1 "${includes[@]}" "$(dirname "$0")/defaults.cpp" "${libs[@]}" \
  install/dji_serial_bridge/lib/libdji_serial_bridge__rosidl_typesupport_cpp.so -L$ros/lib \
  -lrclcpp -lrcl -lrcutils -lrmw -lrcl_logging_interface -ltracetools -llibstatistics_collector \
  -ltf2_ros -ltf2 "${types[@]}" -Wl,--copy-dt-needed-entries \
  -Wl,-rpath-link,$ros/lib:install/dji_serial_bridge/lib:$pkg -o /tmp/t23-defaults
LD_LIBRARY_PATH=$pkg:$LD_LIBRARY_PATH /tmp/t23-defaults > "$OUT/points.txt" 2> "$OUT/node.log"
wc -l "$OUT/points.txt"; sha256sum "$OUT/points.txt"
