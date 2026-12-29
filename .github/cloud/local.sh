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

container=isaac-agent-t23-$variant

in_container() {  # in_container [VAR=value...] command...
  docker exec -i "$container" env "$@"
}

case $cmd in
  prepare)
    mkdir -p "$dir/evidence"
    github=https://github.com/Thornbots
    prepare_tree() {
      local v=$1
      git clone -q --branch nightly $github/thornbots_workspace.git "$dir/$v"
      git -C "$dir/$v" checkout -q --detach "${T23_NIGHTLY:?workspace commit}"
      git -C "$dir/$v" submodule update -q --init --jobs 8 -- "${packages[@]}"
      git -C "$dir/$v/firmware/MCBV3" submodule update -q --init --depth 1 -- taproot-scripts
      if [ "$v" != old ]; then
        git -C "$dir/$v/thornbots_pkg" checkout -q --detach origin/feat/lidar-looks
        git -C "$dir/$v/sim" checkout -q --detach origin/feat/lidar-sees-robots
      fi
      mkdir -p "$dir/$v/sim/.github/cloud"
      cp "$here"/* "$dir/$v/sim/.github/cloud/"
      git -C "$dir/$v" submodule status > "$dir/evidence/shas-$v.txt"
    }
    pids=()
    for v in old new looks; do prepare_tree $v & pids+=($!); done
    for p in "${pids[@]}"; do wait "$p"; done ;;
  build)
    # agent_container.sh needs an image with an admin user, which this one lacks; keep its
    # labels and isolation. No network: everything a run needs is in the image or tree.
    case $variant in old) domain=131 ;; new) domain=132 ;; looks) domain=133 ;; esac
    docker run -d --pull never --init --name "$container" --network none --ipc private --shm-size 2g \
      --memory 10g --label "thornbots.agent=t23-$variant" --label "thornbots.src=$tree" \
      --label "thornbots.domain=$domain" --label "thornbots.partition=agent-t23-$variant-$domain" \
      -e ROS_DOMAIN_ID=$domain -e "GZ_PARTITION=agent-t23-$variant-$domain" \
      -v "$tree:/workspaces/isaac_ros-dev/src" -v "$dir/evidence:/evidence" \
      "$image" sleep infinity
    in_container OUT="/evidence/build-$variant" bash $scripts/build.sh
    # Our own model must not change: compare old and new with diff.
    in_container bash -c "source $scripts/env.sh; source install/setup.bash
      for team in '' red blue; do
        xacro src/sim/urdf/sentry_v2.urdf.xacro opponent:=false team:=\$team
      done > /evidence/own-model-$variant.urdf" ;;
  defaults)  # the same scripted inputs must give the same idle looks in old and new
    in_container OUT="/evidence/defaults-$variant" bash $scripts/defaults.sh ;;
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
    for v in old new looks; do docker rm -f "isaac-agent-t23-$v" || true; done ;;
  *) echo "unknown command $cmd" >&2; exit 2 ;;
esac
