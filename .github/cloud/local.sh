#!/usr/bin/env bash
# Run the T23 comparison in agent containers; usage in README.md, "On one machine".
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
image=${T23_IMAGE:-thornbots-sim:snapshot-2026-09-11-amd64}
packages=(thornbots_pkg sim sentry_localization rf2o_laser_odometry ros2_dji_serial_bridge
  Realsense_ROI_Depth_Rectifier sllidar_ros2 nav_pkg robot_localization isaac_ros_common
  firmware/MCBV3)
cmd=$1; dir=$(realpath -m "$2"); variant=${3:-}
tree=$dir/$variant
scripts=/workspaces/isaac_ros-dev/src/sim/.github/cloud

in_container() {  # in_container VAR=value... -- command...
  ISAAC_ROS_CONTAINER=isaac-agent-t23-$variant \
    "$tree/isaac_ros_common/scripts/dexec.sh" -- env "$@"
}

case $cmd in
  prepare)
    mkdir -p "$dir/evidence"
    workspace=$(git -C "$here" rev-parse --show-superproject-working-tree)
    git -C "$workspace" fetch origin
    for v in old new looks; do
      git -C "$workspace" worktree add --detach "$dir/$v" origin/nightly
      git -C "$dir/$v" submodule update --init --jobs 8 -- "${packages[@]}"
      git -C "$dir/$v/firmware/MCBV3" submodule update --init --depth 1 -- taproot-scripts
      if [ "$v" != old ]; then
        git -C "$dir/$v/thornbots_pkg" checkout --detach origin/feat/lidar-looks
        git -C "$dir/$v/sim" checkout --detach origin/feat/lidar-sees-robots
      fi
      mkdir -p "$dir/$v/sim/.github/cloud"
      cp "$here"/* "$dir/$v/sim/.github/cloud/"
      git -C "$dir/$v" submodule status > "$dir/evidence/shas-$v.txt"
    done ;;
  build)
    "$tree/isaac_ros_common/scripts/agent_container.sh" up "t23-$variant" \
      -w "$tree" -e "$dir/evidence" -i "$image"
    in_container OUT="/evidence/build-$variant" bash $scripts/build.sh
    # Our own model must not change: compare old and new with diff.
    in_container bash -c "source $scripts/env.sh; source install/setup.bash
      for team in '' red blue; do
        xacro src/sim/urdf/sentry_v2.urdf.xacro opponent:=false team:=\$team
      done > /evidence/own-model-$variant.urdf" ;;
  pkgtest)
    in_container OUT="/evidence/pkgtest-$variant" bash -c "source $scripts/env.sh
      source install/setup.bash
      colcon test --packages-select thornbots_pkg sim > \"\$OUT/test.log\" 2>&1 || true
      colcon test-result --verbose > \"\$OUT/result.txt\" || true; tail -1 \"\$OUT/result.txt\"" ;;
  jobs)
    names=()
    case $variant:$4 in
      *:lockstep) names=(match-2 match-3 match-4 match-5 match-6)
        [ "$variant" = new ] || names+=(drive-1) ;;
      old:drift | new:drift) names=(drift-1 drift-2) ;;
      *) echo "no $4 jobs for $variant" >&2; exit 2 ;;
    esac
    looks=(); [ "$variant" != looks ] || looks=(lidar_looks:=true)
    record=; [ "$variant" != looks ] || record=1
    for name in "${names[@]}"; do
      n=${name#*-}
      case $name in
        match-*) delay=$((4 * (n - 1)))
          args="mcb_match amcl_seed:=$n detector_seed:=$n detector_noise:=true"
          args+=" red_delay_s:=$((delay / 10)).$((delay % 10)) ${looks[*]}" ;;
        drive-*) args="mcb_drive amcl_seed:=$n ${looks[*]}" ;;
        drift-*) args="localization_drift headless:=true" ;;
      esac
      out=${name%-*}-$variant-$n rc=0
      # One attempt each; a failure is a result. A fresh OUT is required by run_suite.sh.
      in_container OUT="/evidence/$out" RECORD="$record" ARGS="$args" \
        bash $scripts/run.sh > "$dir/evidence/$out.log" 2>&1 || rc=$?
      echo "$out rc=$rc" | tee -a "$dir/evidence/rc.txt"
    done ;;
  down)
    for v in old new looks; do
      "$dir/$v/isaac_ros_common/scripts/agent_container.sh" down "t23-$v" || true
    done ;;
  *) echo "unknown command $cmd" >&2; exit 2 ;;
esac
