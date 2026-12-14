#!/bin/bash
# Multimodal (Qwen3.5-VL) 视觉大模型 demo 一键启动脚本
# 平台: RK3576
set -e

cd "$(dirname "$(readlink -f "$0")")"

export LD_LIBRARY_PATH="$PWD/lib:$LD_LIBRARY_PATH"
export RKLLM_LOG_LEVEL=1

IMAGE="${1:-data/demo.jpg}"
ENCODER="models/Qwen3.5-0.8B_vision_rk3576.rknn"
LLM="models/Qwen3.5-0.8B_w4a16_g128_rk3576.rkllm"
MAX_NEW_TOKENS=512
MAX_CTX_LEN=4096
CORE_NUM=3
PLATFORM=rk3576

IMG_START="<|vision_start|>"
IMG_END="<|vision_end|>"
IMG_CONTENT="<|image_pad|>"

if [ ! -f "$IMAGE" ]; then
  echo "[ERR] image not found: $IMAGE"
  exit 1
fi
if [ ! -f "$ENCODER" ]; then
  echo "[ERR] encoder model not found: $ENCODER"
  exit 1
fi
if [ ! -f "$LLM" ]; then
  echo "[ERR] llm model not found: $LLM"
  exit 1
fi

echo "[INFO] image    : $IMAGE"
echo "[INFO] encoder  : $ENCODER"
echo "[INFO] llm      : $LLM"
echo "[INFO] platform : $PLATFORM (core_num=$CORE_NUM)"

cat <<'EOF'

======================== 使用示例（分类器场景） ========================
命令参考:
  ./run_demo.sh /home/iflytek/ros2_ws/src/xflz_eai_car1/brics/competition/识别板/日用品类/书包.png

提示词参考（务必以 <image> 开头，否则不会走多模态路径）:
  ⚠️ 复制时保持一整行，中间不要换行！粘贴到 user: 后回车才会送入模型。
  ⚠️ 若终端自动折行显示，那只是视觉换行，不影响内容；但复制过程中
      不要在中间人为按回车，否则会被当成多次输入送出。
--- 从下一行开始复制（整行）---
<image>告诉我你看到的图片中的物品可以分到哪一类，回复内容必须是一个字符。如果是日用品类回复1，是食品类回复2，是电子产品类回复3。
--- 到上一行结束 ---

预期输出:
  robot: 1

其他快捷命令:
  0      -> 使用预置问题 [0]（英文描述图像）
  1      -> 使用预置问题 [1]（中文描述图像）
  clear  -> 清除 KV cache（重置对话历史）
  exit   -> 退出
========================================================================

EOF

exec ./bin/demo \
  "$IMAGE" \
  "$ENCODER" \
  "$LLM" \
  "$MAX_NEW_TOKENS" \
  "$MAX_CTX_LEN" \
  "$CORE_NUM" \
  "$PLATFORM" \
  "$IMG_START" \
  "$IMG_END" \
  "$IMG_CONTENT"
