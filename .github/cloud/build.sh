#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
# The image keeps scons and jinja2 in this venv; colcon needs the system python.
PATH=/opt/mcb-tools/bin:$PATH src/sim/tools/build_mcb_firmware.sh
colcon build --packages-up-to sim sentry_localization --parallel-workers 4 --cmake-args -DBUILD_TESTING=ON
