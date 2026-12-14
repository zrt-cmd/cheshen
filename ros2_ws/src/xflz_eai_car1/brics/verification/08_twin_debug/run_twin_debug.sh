#!/usr/bin/env bash
# 一键启动 真机数字孪生调试台
#
# 智能检测：
#   - /joint_states 未在 → 自动带前置 bringup（base_driver+TF+EKF+servo controller）
#   - 相机话题未在     → 自动带相机驱动（ascamera）
#   - 已在             → 跳过对应驱动，避免重复抢串口/设备
#
# 用法：
#   ./run_twin_debug.sh                  # 一键全量（自动检测前置）
#   ./run_twin_debug.sh --minimal        # 只起调试台（前置你已手动起好）
#   ./run_twin_debug.sh --no-camera      # 不起相机、调试台不订阅相机
#   ./run_twin_debug.sh --detect         # 启用方块检测
#   ./run_twin_debug.sh --port=8002      # 改端口
# 浏览器访问：http://<板子IP>:<port>/
set -e
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd "$(dirname "$0")"

MINIMAL=0; NO_CAMERA=0; DETECT=0; PORT=8001
for a in "$@"; do
  case $a in
    --minimal)  MINIMAL=1 ;;
    --no-camera) NO_CAMERA=1 ;;
    --detect)   DETECT=1 ;;
    --port=*)   PORT="${a#*=}" ;;
    *) echo "未知参数: $a"; exit 1 ;;
  esac
done

base_extra=""
[ "$PORT" != "8001" ] && base_extra="$base_extra port:=$PORT"
[ "$DETECT" = "1" ] && base_extra="$base_extra detect:=true"

# --minimal：只起调试台
if [ "$MINIMAL" = "1" ]; then
  echo ">> 仅启动调试台（前置需已就绪）"
  exec python3 twin_bridge_node.py --port "$PORT" \
    $([ "$NO_CAMERA" = "1" ] && echo --no-camera) \
    $([ "$DETECT" = "1" ] && echo --detect)
fi

# 智能检测前置
HAS_JOINT=0; HAS_CAM=0
timeout 5 ros2 topic info /joint_states >/dev/null 2>&1 && HAS_JOINT=1
if [ "$NO_CAMERA" != "1" ]; then
  timeout 5 ros2 topic info /ascamera_hp60c/camera_publisher/rgb0/image >/dev/null 2>&1 && HAS_CAM=1
fi

if [ "$HAS_JOINT" = "0" ]; then
  echo ">> 未检测到 /joint_states —— 将启动前置 bringup（含 TF/EKF/舵机）"
  base_extra="$base_extra with_bringup:=true"
else
  echo ">> /joint_states 已存在 —— 跳过 bringup"
  base_extra="$base_extra with_bringup:=false"
fi

if [ "$NO_CAMERA" = "1" ]; then
  echo ">> --no-camera：不起相机驱动、调试台不订阅相机"
  base_extra="$base_extra with_camera:=false no_camera:=true"
elif [ "$HAS_CAM" = "0" ]; then
  echo ">> 未检测到相机话题 —— 将启动相机驱动 (ascamera)"
  base_extra="$base_extra with_camera:=true"
else
  echo ">> 相机话题已存在 —— 跳过相机驱动"
  base_extra="$base_extra with_camera:=false"
fi

echo ">> 组合启动调试台 ... 端口 $PORT"
exec ros2 launch launch/twin_debug.launch.py $base_extra
