# 状态机运行状态（监控/调试）
string state                 # 当前 State.name
int32 cube_idx               # 1..3（0=非循环阶段）
string last_error            # 最近错误，空=无
bool running                 # 任务运行中
builtin_interfaces/Time stamp
