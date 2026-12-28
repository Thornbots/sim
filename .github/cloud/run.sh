#!/usr/bin/env bash
set -eo pipefail
cd /workspaces/isaac_ros-dev
export PATH=$PATH:/opt/mcb-tools/bin HOME=/root GZ_IP=127.0.0.1 ROS_DOMAIN_ID=101
export THORNBOTS_REMOTE_DDS=false THORNBOTS_FOXGLOVE=false
source /opt/ros/jazzy/setup.bash
mkdir -p evidence
git config --global --add safe.directory '*'
args=()
if [ "$BACKEND" = renode ]; then
  apt-get update >/dev/null && apt-get install -y --no-install-recommends curl libicu-dev >/dev/null
  src/sim/tools/install_renode.sh /opt/mcb-renode
  (cd src/firmware/MCBV3/MCB-project && scons build robot=sentry profile=release -j4)
  args=(--cmake-args -DSIM_RENODE_ROOT=/opt/mcb-renode/renode_1.17.0-portable)
else
  apt-get update >/dev/null && apt-get install -y --no-install-recommends python3-jinja2 >/dev/null
  src/sim/tools/build_mcb_firmware.sh
fi
colcon build --packages-up-to sim --parallel-workers 4 "${args[@]}"
source install/setup.bash
rc=0
if [ "$PARKED" = 1 ]; then
  src/sim/tools/run_suite.sh mcb_parked backend:=hosted headless:=true speeds:=0 duration:=5 \
    log_dir:=/workspaces/isaac_ros-dev/evidence || rc=$?
else
src/sim/tools/run_suite.sh mcb_route route_team:="$TEAM" backend:="$BACKEND" headless:=true \
  log_dir:=/workspaces/isaac_ros-dev/evidence pytest_args:="--chassis-power $POWER --carry-only" || rc=$?
fi
cp /tmp/sim_suite_*.log evidence/ 2>/dev/null || true
chmod -R a+rX evidence
exit $rc
