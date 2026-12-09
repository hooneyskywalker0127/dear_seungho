#!/usr/bin/env bash
# Re-create ros2_ws/src/third_party at the exact commits used, with our patches applied.
#   FAST_LIO (hku-mars, ROS2 branch) + ikd-Tree submodule; the patch
#     - removes the livox_ros_driver2 / pcl_ros dependencies (we only use sensor_msgs/PointCloud2),
#     - builds as C++17 and links tf2_ros directly (needed on ROS 2 Jazzy),
#     - adds the opt-in parameter mapping.gravity_align (level the camera_init frame at start-up).
# Then: cd ros2_ws && source /opt/ros/jazzy/setup.bash &&
#       MAKEFLAGS=-j4 colcon build --parallel-workers 2 --symlink-install --packages-select fast_lio \
#           --cmake-args -DCMAKE_BUILD_TYPE=Release
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TP="$REPO/ros2_ws/src/third_party"
FAST_LIO_SHA=cc3c9e8b1469b33b8072764d6db2348ed6dc597f   # hku-mars/FAST_LIO, branch ROS2
# ikd-Tree submodule resolves to e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4 (pinned by the commit above)

mkdir -p "$TP"
if [ -e "$TP/FAST_LIO" ]; then
    echo "$TP/FAST_LIO already exists - remove it to re-fetch" >&2
    exit 1
fi
git clone https://github.com/hku-mars/FAST_LIO.git "$TP/FAST_LIO"
git -C "$TP/FAST_LIO" checkout --detach "$FAST_LIO_SHA"
git -C "$TP/FAST_LIO" submodule update --init --recursive
git -C "$TP/FAST_LIO" apply "$REPO/ros2_ws/patches/fast_lio_no_livox_jazzy.patch"
echo "FAST_LIO @ $FAST_LIO_SHA fetched and patched."
