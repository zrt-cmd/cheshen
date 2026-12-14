# 单行 OCR 识别结果
string text              # 识别出的文本内容
float32 confidence       # 置信度 0-1
int32[8] box             # 四角像素坐标 (x,y)*4：左上、右上、右下、左下
