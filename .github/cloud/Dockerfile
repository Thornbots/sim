# ROS packages pinned to the 2026-09-11 snapshot: newer gz-sensors moves the lidar grid.
FROM ghcr.io/thornbots/isaac-ros:ros-ci-49aaa6dadd5cd392c681e76a-amd64
RUN set -e; apt-get update; apt-get install -y --no-install-recommends gnupg curl; \
    export GNUPGHOME=$(mktemp -d); \
    gpg --batch --keyserver hkps://keyserver.ubuntu.com --recv-keys 4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA; \
    gpg --export 4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA > /usr/share/keyrings/ros-snapshots.gpg; \
    grep -rl packages.ros.org /etc/apt/sources.list.d /etc/apt/sources.list 2>/dev/null | xargs -r rm -f; \
    echo 'deb [signed-by=/usr/share/keyrings/ros-snapshots.gpg] http://snapshots.ros.org/jazzy/2026-09-11/ubuntu noble main' > /etc/apt/sources.list.d/ros-snapshot.list; \
    printf 'Package: *\nPin: origin snapshots.ros.org\nPin-Priority: 1001\n' > /etc/apt/preferences.d/ros-snapshot; \
    apt-get update; apt-get dist-upgrade -y --allow-downgrades; \
    apt-get install -y --no-install-recommends gcc-arm-none-eabi libstdc++-arm-none-eabi-newlib \
      binutils-arm-none-eabi cmake
