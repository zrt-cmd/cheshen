"""语音播报能力封装（stub：仅发话题，引擎未实现）。

TTS 引擎当前为 stub（car1_speech 的 tts_node 未实现），此处只把文本发布到
/interaction/tts/speak 话题。引擎实现后自动生效。
"""
from std_msgs.msg import String

from .base_skill import SkillResult


class TtsSkill:
    def __init__(self, node, speak_topic='/interaction/tts/speak'):
        self._node = node
        self._pub = node.create_publisher(String, speak_topic, 10)

    def speak(self, text: str, blocking=True) -> SkillResult:
        self._node.get_logger().info(f'[tts] {text}')
        self._pub.publish(String(data=text))
        return SkillResult.ok()
