# YOLO-OBB 分类 + 旋转框结果
int32 class_id              # 类别 id（18 类 0-17；验证阶段为 DOTA 15 类）
string item_name            # 物品名（苹果/香蕉/...）
string category             # 大类：食品类/日用品类/电子产品类
int32 category_index        # 1=日用品 2=食品 3=电子
float32 confidence          # 置信度 0-1
float32 cx                  # 旋转框中心 x（像素）
float32 cy                  # 旋转框中心 y（像素）
float32 w                   # 旋转框宽（像素）
float32 h                   # 旋转框高（像素）
float32 angle               # 旋转角（弧度）
