#!/usr/bin/env bash
# Run on the C1. Keep this terminal open while using the nodes.
set -eo pipefail

case "${1:-}" in
    '') ;;
    --check) ;;
    --pickup-only) ;;
    *) echo "用法：bash $0 [--check | --pickup-only]" >&2; exit 2 ;;
esac

workspace="$HOME/ros2_ws"
map="$workspace/src/xflz_eai_car1/brics/maps/brics_field.yaml"
speech="$workspace/install/car1_speech/share/car1_speech/config"
venv_packages="$HOME/ros2_venv/lib/python3.10/site-packages"

for file in /opt/ros/humble/setup.bash "$workspace/install/local_setup.bash" \
    "$map" "$speech/tts.yaml" "$speech/wake_word.yaml"; do
    if [[ ! -r "$file" ]]; then
        echo "缺少启动文件 $file" >&2
        exit 1
    fi
done
if [[ ! -d "$venv_packages" ]]; then
    echo "缺少车载 Python 依赖目录 $venv_packages" >&2
    exit 1
fi

source /opt/ros/humble/setup.bash
source "$workspace/install/local_setup.bash"
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
export PYTHONPATH="$venv_packages${PYTHONPATH:+:$PYTHONPATH}"

for package in car1_navigation car1_arm_controller car1_yolo_perception \
    car1_rknn_perception car1_speech car1_brics_task; do
    ros2 pkg prefix "$package" >/dev/null
done

check_nodes() {
    local nodes
    nodes=$(timeout 10s ros2 node list --no-daemon --spin-time 2) || return 2
    if grep -Ex '/(car1_base_driver|odom_publisher|servo_controller|arm_controller|bt_navigator|ocr_node|cube_detector|web_detect|tts_node|wake_word_node|mission_orchestrator|ascamera_hp60c/camera_publisher)' <<< "$nodes"; then
        return 1
    fi
}

if [[ "${1:-}" == --check ]]; then
    echo "启动文件和 ROS 包检查通过。当前已运行的车载节点"
    if check_nodes; then
        echo "无"
    elif [[ $? == 2 ]]; then
        echo "无法读取 ROS 节点列表" >&2
        exit 1
    fi
    exit 0
fi

state_dir="$HOME/.cache/car1_nodes"
mkdir -p "$state_dir"
pickup_dir="$state_dir/pickup_retest"
if [[ "${1:-}" == --pickup-only && ! -r "$pickup_dir/mission.py" ]]; then
    echo "缺少第一块复测程序 $pickup_dir/mission.py" >&2
    exit 1
fi
exec 9>"$state_dir/start.lock"
if ! flock -n 9; then
    echo "已有一键启动脚本在运行。" >&2
    exit 1
fi
if ! check_nodes; then
    echo "上方有已运行的节点，或 ROS 节点列表不可用。请确认旧启动窗口已退出。" >&2
    exit 1
fi

logs=$(mktemp -d "$state_dir/run.XXXXXX")
pids=()
signal_groups() {
    local sig=$1 pid
    for pid in "${pids[@]}"; do
        kill "-$sig" -- "-$pid" 2>/dev/null || true
    done
}

wait_for_groups() {
    local deadline=$((SECONDS + $1))
    local pid alive
    while (( SECONDS < deadline )); do
        alive=0
        for pid in "${pids[@]}"; do
            if kill -0 -- "-$pid" 2>/dev/null; then alive=1; fi
        done
        if (( ! alive )); then return 0; fi
        sleep 0.2
    done
    return 1
}

cleanup() {
    trap - EXIT
    trap '' INT TERM HUP
    signal_groups INT
    if ! wait_for_groups 12; then
        signal_groups TERM
        if ! wait_for_groups 3; then
            # A ROS node can shut down its context but keep a web thread alive.
            signal_groups KILL
            if ! wait_for_groups 2; then
                echo "关闭已发出，仍在等待系统回收进程。日志 $logs" >&2
                return
            fi
        fi
    fi
    echo "本次启动的节点已关闭。日志 $logs"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

start_node() {
    local name=$1
    shift
    local log="$logs/$name.log"
    : >"$log"
    setsid "$@" >>"$log" 2>&1 </dev/null 9>&- &
    pids+=("$!")
}

echo "正在启动车载节点。日志 $logs"
start_node video ros2 launch car1_yolo_perception detect_web.launch.py web_port:=8899
start_node navigation ros2 launch car1_navigation navigation.launch.py \
    map_file:="$map" use_rviz:=false run_init_pose:=false
start_node arm ros2 launch car1_arm_controller arm_controller.launch.py start_bringup:=false
start_node ocr ros2 launch car1_rknn_perception ocr.launch.py
start_node tts ros2 run car1_speech tts_node --ros-args --params-file "$speech/tts.yaml"
start_node voice ros2 run car1_speech wake_word_node --ros-args \
    --params-file "$speech/wake_word.yaml" -p start_service:=/c1_manual_voice_inactive
if [[ "${1:-}" == --pickup-only ]]; then
    start_node mission bash -c 'cd "$1"; shift; exec "$@"' _ "$logs" \
        python3 -u "$pickup_dir/mission.py" --ros-args \
        -p auto_start:=false -p startup_check_timeout:=95.0 \
        -r /mission_orchestrator/start:=/c1_pickup_only/start
    printf '%s\n' "$logs" >"$pickup_dir/log_dir"
else
    start_node mission ros2 run car1_brics_task mission_orchestrator --ros-args \
        -p auto_start:=false -p startup_check_timeout:=95.0
fi

deadline=$((SECONDS + 110))
while (( SECONDS < deadline )); do
    for pid in "${pids[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            echo "有启动进程提前退出。请查看 $logs" >&2
            exit 1
        fi
    done
    if grep -Fq '核心模块就绪，可正常执行任务' "$logs/mission.log" &&
        grep -F 'lifecycle_manager_navigation' "$logs/navigation.log" | grep -F 'Managed nodes are active' >/dev/null; then
        echo "节点已就绪。比赛节点待命，Ctrl+C 关闭本次启动的节点。"
        if wait -n; then
            echo "有启动进程已退出。请查看 $logs" >&2
        else
            echo "有启动进程异常退出。请查看 $logs" >&2
        fi
        exit 1
    fi
    sleep 1
done

echo "等待节点就绪超时。请查看 $logs" >&2
exit 1
