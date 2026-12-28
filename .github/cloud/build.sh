#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
src/sim/tools/build_mcb_firmware.sh
colcon build --packages-up-to sim sentry_localization --parallel-workers 4 --cmake-args -DBUILD_TESTING=ON
