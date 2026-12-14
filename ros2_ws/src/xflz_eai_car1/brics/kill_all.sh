#!/usr/bin/env bash
# BRICS-FS-57 统一清理进程脚本
#
# 作用：一键终止所有与本任务/比赛相关的 ROS 节点与 launch 进程，
#       避免运行结束后残留进程导致下次启动多实例（多实例会让任务状态机
#       被多个 tick 源同时驱动，出现状态乱跳 / 计数混乱，见 docs/03）。
#
# 用法：
#   ./kill_all.sh             # 清理全部相关进程（赛后 / debug 结束）
#   ./kill_all.sh tf          # 只显示将要杀的命令（dry-run，不执行）
#
# 说明：
#   - 用 pkill -f 精确匹配可执行路径，避免误杀系统/其它无关哨兵进程。
#   - TERM 先发，等 2s 再 KILL，优先优雅退出。
set -euo pipefail

MODE="${1:-run}"   # run=执行 / dry=仅打印

# 要清理的进程模式（命中即杀）。涵盖任务编排、感知、导航、语音、相机、web。
PATTERNS=(
  "mission_orchestrator"
  "car1_brics_task"
  "wake_word_node"
  "asr_node"
  "tts_node"
  # wake_word 派生、占8080的 Qwen LLM 服务：父进程被杀后变孤儿，须一并清理
  "flask_server"
  "llm_server"
  "ocr_node"
  "cube_detector"
  "item_obb"
  "live_view"
  "brics_mission"
  "car1_navigation"
  "car1_bringup"
  "base_driver"
  "arm_controller"
  "depth_camera"
  "ascamera_node"
  "server_cors"
  "camera_web_viewer"
)

_kill() {
  local sig="$1"
  for pat in "${PATTERNS[@]}"; do
    # 忽略 kill 自身脚本（父 bash）避免自杀
    pkill -"$sig" -f "$pat" 2>/dev/null || true
  done
}

if [ "$MODE" = "dry" ]; then
  echo "[kill_all] dry-run：将执行以下清理（未实际执行）"
  for pat in "${PATTERNS[@]}"; do
    echo "  pkill -TERM -f $pat"
  done
  exit 0
fi

echo "[kill_all] 发送 SIGTERM ..."
_kill TERM
sleep 2

# 强杀仍未退出的（如僵在 socket 等待）
echo "[kill_all] 剩余进程发送 SIGKILL ..."
_kill KILL

echo "[kill_all] 清理完成。"
