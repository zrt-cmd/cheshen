"""国赛 M1 唤醒触发节点。

任意一个唤醒词（小飞小飞 / 快速出发 / 执行任务）命中，即触发任务启动。
不复用 brics 的 ASR / LLM 链路；复用 sherpa-onnx KWS 引擎 + 模型 + 麦克风工具。

触发链路（命中任一唤醒词）：
  1. 发布 /wake_trigger/detected (String=命中词)        [trigger_mode 含 topic]
  2. 播报提示词「出发」(TTS /interaction/tts/speak)      [play_prompt 参数，可选]
  3. 调 /mission_orchestrator/start (Trigger)           [trigger_mode 含 service]

独立验证：
  - trigger_mode:=topic   只验 detected 话题（mock 订阅端）
  - trigger_mode:=service 只验 start 服务（mock 服务节点）
  - trigger_mode:=both    两者都做（默认）

注：机械臂就位/防撞姿态由 M2 窄道节点在穿通道前负责（本节点不再摆臂）。
"""
import os
import re
import signal
import sys
import threading
import time
from pathlib import Path
from queue import Queue, Empty

# sherpa_onnx / requests 装在 /home/iflytek/ros2_venv；ros2 run 的 shebang 用系统
# python3，这里把 venv site-packages 提前加进 sys.path（必须在 import sherpa_onnx 之前，
# 否则 ModuleNotFoundError）。参照 brics wake_word_node.py 的做法。
_VENV_SITE = '/home/iflytek/ros2_venv/lib/python3.10/site-packages'
if os.path.isdir(_VENV_SITE) and _VENV_SITE not in sys.path:
    sys.path.insert(0, _VENV_SITE)

# 复用麦克风增益/切换工具
_AUDIO_UTILS = Path('/home/iflytek/ros2_ws/src/xflz_eai_car1/interaction/car1_interaction/tools')
if str(_AUDIO_UTILS) not in sys.path:
    sys.path.insert(0, str(_AUDIO_UTILS))

import rclpy
import numpy as np
import sherpa_onnx
from rclpy.node import Node
from std_msgs.msg import Bool, String

SAMPLE_RATE = 16000


def _default_keywords_file():
    """生成三词 keywords 文件（sherpa-onnx KWS 格式：拼音串 @词名）。

    ⚠️ 拼音需与模型 tokens 对齐，否则对应词不命中。快速出发/执行任务 的
    拼音为占位，若实测不命中需按模型 phones 更正（见 TODO）。
    """
    import tempfile
    fd, path = tempfile.mkstemp(suffix='.txt')
    with os.fdopen(fd, 'w') as f:
        f.write('x iǎo f ēi x iǎo f ēi @小飞小飞\n')
        f.write('k uài s ù ch ū f ā @快速出发\n')
        # ⚠️ 声母复合音必须用单 token：执=zh（不能拆成 z h）。行=x íng、任=r èn、务=w ù。
        f.write('zh í x íng r èn w ù @执行任务\n')
    return path


class WakeTriggerNode(Node):
    def __init__(self):
        super().__init__('wake_trigger_node')

        # ---- 参数 ----
        self.declare_parameter('wake_words', ['小飞小飞', '快速出发', '执行任务'])
        self.declare_parameter('trigger_mode', 'both')  # service / topic / both
        self.declare_parameter('start_service', '/mission_orchestrator/start')
        self.declare_parameter('single_shot', True)
        self.declare_parameter('sensitivity', 0.25)
        self.declare_parameter('kws_model_dir', '/home/iflytek/models/zipformer_kws')
        self.declare_parameter('keywords_file', '')
        self.declare_parameter('audio_device_index', -1)
        self.declare_parameter('capture_volume', 88)
        self.declare_parameter('play_prompt', True)
        self.declare_parameter('prompt_text', '出发')

        self.wake_words = self.get_parameter('wake_words').value
        self.trigger_mode = self.get_parameter('trigger_mode').value
        self.start_service = self.get_parameter('start_service').value
        self.single_shot = self.get_parameter('single_shot').value
        self.sensitivity = self.get_parameter('sensitivity').value
        self.kws_model_dir = self.get_parameter('kws_model_dir').value
        self.keywords_file = self.get_parameter('keywords_file').value
        self.capture_volume = self.get_parameter('capture_volume').value
        self.play_prompt = self.get_parameter('play_prompt').value
        self.prompt_text = self.get_parameter('prompt_text').value

        # ---- 发布 ----
        self.detected_pub = self.create_publisher(String, '/wake_trigger/detected', 10)
        self.wake_legacy_pub = self.create_publisher(Bool, '/interaction/wake_word/detected', 10)
        self.tts_pub = self.create_publisher(String, '/interaction/tts/speak', 10)

        # ---- 触发 start 服务 ----
        from std_srvs.srv import Trigger
        self.start_client = self.create_client(Trigger, self.start_service)

        self._wake_enabled = True

        # ---- 音频设备 ----
        self._alsa_device = self._detect_mic_device()
        self._setup_mic()

        # ---- KWS 引擎（仅 KWS，无 ASR/LLM）----
        self._init_kws()

        # ---- 采集线程 ----
        self._running = True
        self._audio_queue = Queue(maxsize=100)
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

        self.get_logger().info(
            f'wake_trigger 就绪。词={self.wake_words} mode={self.trigger_mode} '
            f'设备={self._alsa_device} 触发={self.start_service}')

    # ------------------------------------------------------------------
    # 音频设备
    # ------------------------------------------------------------------
    def _detect_mic_device(self):
        try:
            out = __import__('subprocess').run(['arecord', '-l'], capture_output=True,
                                               text=True, check=False).stdout
            for line in out.split('\n'):
                if 'ES8388' in line.upper() or 'RK' in line.upper():
                    m = re.search(r'card\s+(\d+):.*device\s+(\d+)', line)
                    if m:
                        return f'plughw:{m.group(1)},{m.group(2)}'
        except Exception:
            pass
        return 'plughw:0,0'

    def _setup_mic(self):
        try:
            from audio_utils import (switch_input_to_mic, apply_capture_volume,
                                     enable_alc, setup_speaker)
            card = int(self._alsa_device.split(':')[1].split(',')[0])
            enable_alc(card)
            setup_speaker(card)
            switch_input_to_mic(card)
            apply_capture_volume(card, self.capture_volume)
        except Exception as e:
            self.get_logger().warn(f'麦克风配置失败（继续用默认）: {e}')

    # ------------------------------------------------------------------
    # KWS 引擎
    # ------------------------------------------------------------------
    def _init_kws(self):
        kw_file = self.keywords_file
        if not kw_file or not os.path.isfile(kw_file):
            kw_file = _default_keywords_file()
        self.kws = sherpa_onnx.KeywordSpotter(
            tokens=os.path.join(self.kws_model_dir, 'tokens.txt'),
            encoder=os.path.join(self.kws_model_dir,
                                 'encoder-epoch-13-avg-2-chunk-16-left-64.int8.onnx'),
            decoder=os.path.join(self.kws_model_dir,
                                 'decoder-epoch-13-avg-2-chunk-16-left-64.onnx'),
            joiner=os.path.join(self.kws_model_dir,
                                'joiner-epoch-13-avg-2-chunk-16-left-64.int8.onnx'),
            keywords_file=kw_file,
            num_threads=1, sample_rate=SAMPLE_RATE, max_active_paths=4,
            keywords_score=1.0, keywords_threshold=self.sensitivity,
            num_trailing_blanks=2, provider='cpu',
        )
        self._kws_stream = self.kws.create_stream()
        self.get_logger().info(f'KWS 引擎就绪（{self.wake_words}）')

    # ------------------------------------------------------------------
    # 采集线程
    # ------------------------------------------------------------------
    def _capture_loop(self):
        self.get_logger().info(f'录音线程: {self._alsa_device}')
        try:
            alsa = sherpa_onnx.Alsa(self._alsa_device)
            actual_rate = alsa.actual_sample_rate
            effective_rate = actual_rate if actual_rate > 0 else SAMPLE_RATE
            while self._running and rclpy.ok():
                samples = alsa.read(4000)   # ~250ms
                if not samples:
                    continue
                try:
                    self._audio_queue.put((samples, effective_rate), timeout=0.5)
                except queue.Full:
                    try:
                        self._audio_queue.get_nowait()
                    except Empty:
                        pass
                    try:
                        self._audio_queue.put_nowait((samples, effective_rate))
                    except Exception:
                        pass
        except Exception as e:
            self.get_logger().error(f'采集循环异常: {e}')

    # ------------------------------------------------------------------
    # 主循环：KWS 监听
    # ------------------------------------------------------------------
    def run(self):
        def on_signal(signum, frame):
            self._running = False
        signal.signal(signal.SIGINT, on_signal)
        signal.signal(signal.SIGTERM, on_signal)

        while self._running and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                samples, rate = self._audio_queue.get(timeout=0.1)
            except Empty:
                continue
            if not self._wake_enabled:
                continue
            self._kws_stream.accept_waveform(rate, samples)
            while self.kws.is_ready(self._kws_stream):
                self.kws.decode_stream(self._kws_stream)
            result = self.kws.get_result(self._kws_stream)
            if result:
                kw = result.split('@')[-1].strip() if '@' in result else result.strip()
                self.kws.reset_stream(self._kws_stream)
                self.get_logger().info(f'[KWS] 唤醒: {kw}')
                self._on_wake(kw)

    def destroy_node(self):
        self._running = False
        super().destroy_node()

    # ------------------------------------------------------------------
    # 唤起成功动作
    # ------------------------------------------------------------------
    def _on_wake(self, kw):
        # 1. detected 事件
        if self.trigger_mode in ('topic', 'both'):
            self.detected_pub.publish(String(data=kw))
            self.wake_legacy_pub.publish(Bool(data=True))
            self.get_logger().info(f'[detected] {kw}')
        # 2. 播报提示词「出发」
        if self.play_prompt:
            self.tts_pub.publish(String(data=self.prompt_text))
            self.get_logger().info(f'[tts] {self.prompt_text}')
        # 3. 调 start 服务
        if self.trigger_mode in ('service', 'both'):
            self._call_start_service()
        # 命中即禁用唤醒（防重复触发）
        if self.single_shot:
            self._wake_enabled = False
            self.get_logger().info('single_shot：已禁用唤醒')

    def _call_start_service(self):
        if not self.start_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn(f'启动 service 未就绪: {self.start_service}')
            return
        from std_srvs.srv import Trigger
        self.start_client.call_async(Trigger.Request())
        self.get_logger().info(f'已请求 {self.start_service}')


def main(args=None):
    rclpy.init(args=args)
    node = WakeTriggerNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
