# 3 个仓库位置 -> 类别 映射（SCAN_WAREHOUSES 完成后发布）
string[] warehouse_ids       # waypoint 名，如 ["warehouse_A","warehouse_B","warehouse_C"]
string[] categories          # 标准标签，如 ["食品仓库","日用品仓库","电子产品仓库"]
bool valid                   # 3 类是否全部匹配完成
builtin_interfaces/Time stamp
