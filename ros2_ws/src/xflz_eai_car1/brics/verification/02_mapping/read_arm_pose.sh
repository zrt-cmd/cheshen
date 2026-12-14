#!/bin/bash
# 读取机械臂 6 个舵机当前 PWM 值（先触发真实读取，再输出）
# 用法: ./read_arm_pose.sh

echo ">>> 触发舵机实际位置读取..."
ros2 service call /servo_controller/refresh_positions std_srvs/srv/Trigger 2>/dev/null | grep success

echo ""
echo ">>> 当前 PWM 值（脉冲）:"
ros2 topic echo /servo_controller/servo_states --once 2>/dev/null | \
  awk '/id:/{id=$2} /position:/{
    name = (id==0)?"arm_joint1":(id==1)?"arm_joint2":(id==2)?"arm_joint3":\
           (id==3)?"arm_joint4":(id==4)?"arm_joint5":"r_joint"
    printf "  %-12s (id=%d)  pulse = %d\n", name, id, $2
  }'

echo ""
echo ">>> 当前角度（弧度）:"
ros2 topic echo /joint_states --once 2>/dev/null | \
  python3 -c "
import sys, yaml
data = yaml.safe_load(sys.stdin)
for n, p in zip(data['name'], data['position']):
    print(f'  {n:<12}  rad = {p:+.3f}  ({p*57.3:+.1f}°)')
"

echo ""
echo ">>> 可复制到 init_pose.yaml 的格式:"
ros2 topic echo /servo_controller/servo_states --once 2>/dev/null | \
  awk '/id:/{id=$2} /position:/{
    name = (id==0)?"arm_joint1":(id==1)?"arm_joint2":(id==2)?"arm_joint3":\
           (id==3)?"arm_joint4":(id==4)?"arm_joint5":"r_joint"
    printf "      %s: %d\n", name, $2
  }'
