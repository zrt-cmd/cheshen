"""能力封装公共基类：SkillResult + 异步 future 同步等待工具。"""
from dataclasses import dataclass, field
from typing import Any

from rclpy.node import Node


class MissionStopped(Exception):
    """The current tick was interrupted by a stop or reset service."""


def check_mission_stop(node):
    if getattr(node, 'mission_interrupted', False) is True:
        raise MissionStopped()


@dataclass
class SkillResult:
    """能力调用结果。

    success=False 且 message=='running' 表示异步操作进行中（调用方应在后续 tick
    重试）；message 其它值表示明确失败原因。
    """
    success: bool
    data: Any = None
    message: str = ''

    @staticmethod
    def running() -> 'SkillResult':
        return SkillResult(False, message='running')

    @staticmethod
    def ok(data: Any = None) -> 'SkillResult':
        return SkillResult(True, data=data)

    @staticmethod
    def fail(reason: str) -> 'SkillResult':
        return SkillResult(False, message=reason)


def wait_future(node: Node, future, timeout: float, poll: float = 0.05) -> SkillResult:
    """阻塞等待一个 rclpy future 完成（在 SingleThreadedExecutor 下也正确）。

    关键：轮询时用 node.executor.spin_once() 推进 future，而不是纯 time.sleep。
    mission_orchestrator 用 SingleThreadedExecutor，service 响应 future 必须靠 executor
    spin 才推进；若只 sleep 不 spin，future 永不完成 → 必然超时（曾致 OCR 恒返回 None，
    仓库映射 0/3）。

    future 未完成且未超时返回 SkillResult.running()；超时返回 fail('timeout')；
    完成返回 ok(response)。若响应带 success=False，则返回 fail（message/error 字段）。
    仅用于快速同步点（如 OCR 单次 <500ms），避免在 tick 主循环里长期阻塞。
    """
    import time
    start = time.time()
    while not future.done():
        check_mission_stop(node)
        if time.time() - start > timeout:
            return SkillResult.fail('timeout')
        try:
            ex = getattr(node, 'executor', None)
            if ex is not None:
                ex.spin_once(timeout_sec=poll)
            else:
                time.sleep(poll)
        except Exception:
            time.sleep(poll)
    check_mission_stop(node)
    resp = future.result()
    if resp is not None and hasattr(resp, 'success') and not resp.success:
        msg = getattr(resp, 'message', '') or getattr(resp, 'error', '') or 'service failed'
        return SkillResult.fail(msg)
    return SkillResult.ok(resp)
