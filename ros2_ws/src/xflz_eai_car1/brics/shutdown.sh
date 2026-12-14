#!/usr/bin/env bash
# BRICS-FS-57 一键优雅关闭
#
# 顺序：停任务 → 取消导航 → 机械臂回位 → 松开夹爪 → 清理全部进程。
# 每步 || true 容错：对应 service/action 不存在时继续后续步骤。
# 用法：bash src/xflz_eai_car1/brics/shutdown.sh
set -uo pipefail

echo "[shutdown] 1/5 停止任务状态机 ..."
ros2 service call /mission_orchestrator/stop std_srvs/srv/Trigger "{}" || true

echo "[shutdown] 2/5 取消导航 goal ..."
ros2 action cancel /navigate_to_pose || true
sleep 1

echo "[shutdown] 3/5 机械臂回位 ..."
ros2 service call /arm_controller/go_home std_srvs/srv/Trigger "{}" || true

# 注：若机械臂正夹着物品导致回位卡住，可把 3/4 两步顺序对调（先松开再回位）。
echo "[shutdown] 4/5 松开夹爪 ..."
ros2 service call /arm_controller/set_gripper std_srvs/srv/SetBool "{data: true}" || true
sleep 1

echo "[shutdown] 5/5 清理全部进程 ..."
bash "$(dirname "$0")/kill_all.sh"
