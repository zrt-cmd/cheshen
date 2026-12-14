#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/local_setup.bash"
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
export PYTHONPATH="$HOME/ros2_venv/lib/python3.10/site-packages${PYTHONPATH:+:$PYTHONPATH}"
base="$HOME/.cache/car1_nodes/pickup_retest"
cd "$(cat "$base/log_dir")"
test ! -e start_requested
if ! grep -Fq '核心模块就绪，可正常执行任务' mission.log; then
    echo '请等第一块复测节点就绪后再发车。' >&2
    exit 1
fi
cp "$base/initial_pose_fit.json" ./initial_pose_fit.json
echo "本次日志和视频目录 $PWD"
timeout 20s python3 -u "$base/localize.py"
publish_recording() {
    if [[ -s pickup_rgb.mp4 ]]; then
        ln -sfn -- "$PWD/pickup_rgb.mp4" "$base/latest_rgb.mp4"
    fi
}
trap publish_recording EXIT
python3 -u "$base/observer.py"
