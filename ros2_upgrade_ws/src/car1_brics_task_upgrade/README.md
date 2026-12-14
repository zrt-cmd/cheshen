# C1 预赛升级版

先走固定取物航点，未找到时从当前位置深度补扫。首趟 OCR 建立仓库映射，后续直接前往对应仓位。最终返回停车位。

在车载终端按顺序加载 ROS Humble、~/ros2_ws/install/local_setup.bash 和 ~/ros2_upgrade_ws/install/local_setup.bash，沿用现场 ROS_DOMAIN_ID。启动入口为 `ros2 launch car1_brics_task_upgrade pickup.launch.py`，需要启动整套车载节点时附加 `start_stack:=true`。任务保持待命，启动、停止和检查接口仍为 `/pickup_upgrade/start`、`/pickup_upgrade/stop`、`/pickup_upgrade/check`。
