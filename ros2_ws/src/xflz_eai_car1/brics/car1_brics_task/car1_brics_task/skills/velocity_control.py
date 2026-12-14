"""Request an acknowledged velocity source from the chassis controller."""
import time

from car1_base_driver_msgs.srv import SetVelocitySource

from .base_skill import SkillResult


class VelocityControl:
    SWITCH_TIMEOUT = 2.0

    def __init__(self, node):
        self._client = node.create_client(SetVelocitySource, '/odom_publisher/set_velocity_source')
        self._requested = None
        self._future = None
        self._acknowledged = False
        self._deadline = 0.0

    def select(self, source):
        if source != self._requested:
            self._requested = source
            self._future = None
            self._acknowledged = False
            self._deadline = time.monotonic() + self.SWITCH_TIMEOUT
        if self._acknowledged:
            return SkillResult.ok()

        if self._future is not None and self._future.done():
            try:
                response = self._future.result()
            except Exception as exc:
                self._requested = None
                return SkillResult.fail(f'velocity source request failed: {exc}')
            if response is not None and response.success:
                self._acknowledged = True
                return SkillResult.ok()
            self._requested = None
            return SkillResult.fail('velocity source rejected by chassis')

        if time.monotonic() >= self._deadline:
            if self._future is not None:
                self._future.cancel()
            self._requested = None
            return SkillResult.fail('velocity source acknowledgment timed out')

        if self._future is None and self._client.service_is_ready():
            try:
                request = SetVelocitySource.Request()
                request.source = source
                request.sequence = time.monotonic_ns()
                self._future = self._client.call_async(request)
            except Exception as exc:
                self._requested = None
                return SkillResult.fail(f'velocity source request failed: {exc}')
        return SkillResult.running()
