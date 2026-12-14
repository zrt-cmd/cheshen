# 单类方块检测结果（含深度 3D 定位；验证阶段仅填 2D 字段）
int32 class_id              # 类别 id（单类 = 0）
float32 confidence          # 置信度 0-1
int32[4] bbox               # 轴对齐像素框：x1, y1, x2, y2
float32 x                   # 3D 中心 x（camera_depth_optical_frame，米）
float32 y                   # 3D 中心 y
float32 z                   # 3D 中心 z（深度）
bool has_depth              # 深度是否有效（false = 需平面投影兜底）
