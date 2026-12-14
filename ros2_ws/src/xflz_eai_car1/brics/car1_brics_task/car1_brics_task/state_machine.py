"""通用 tick 驱动状态机（零外部依赖）。

用法（在 mission_orchestrator 里）：
    sm = StateMachine()
    sm.register(State.INIT, self._handle_init, SPEC_INIT, TRANSITIONS[State.INIT])
    # 每 0.1s 调一次 sm.tick(ctx)

handler 签名: fn(ctx) -> outcome
outcome ∈ {OUT_RUNNING, OUT_SUCCEEDED, OUT_RETRY, OUT_ABORTED}
"""
import time
from dataclasses import dataclass
from typing import Any, Callable

OUT_RUNNING = 'running'
OUT_SUCCEEDED = 'succeeded'
OUT_RETRY = 'retry'
OUT_ABORTED = 'aborted'
OUT_REDO = 'redo'   # 业务重做：跳转到注册的 redo 目标（如空抓回 LOCATE），与 RETRY(原地) 区分


@dataclass
class StateSpec:
    timeout: float | None = None    # 秒；None=不限时
    max_retries: int = 0            # 0=不重试
    on_timeout: str = 'retry'       # retry | abort | ignore

    @classmethod
    def from_dict(cls, d: dict) -> 'StateSpec':
        return cls(
            timeout=d.get('timeout'),
            max_retries=d.get('max_retries', 0),
            on_timeout=d.get('on_timeout', 'retry'),
        )


class StateMachine:
    def __init__(self, log=None):
        self._handlers: dict[Any, Callable] = {}
        self._specs: dict[Any, StateSpec] = {}
        self._transitions: dict[Any, dict[str, Any]] = {}
        self._on_enter: dict[Any, Callable] = {}
        self.state = None
        self._state_enter_time = 0.0
        self._retry_count = 0
        self._log = log or (lambda s: None)
        self._on_abort = None
        self._generation = 0
        self._retry_at = 0.0

    def register(self, state, handler, spec: StateSpec, transitions: dict, on_enter=None):
        self._handlers[state] = handler
        self._specs[state] = spec
        self._transitions[state] = transitions
        if on_enter:
            self._on_enter[state] = on_enter

    def set_abort_target(self, target):
        """OUT_ABORTED 时统一跳转的目标（默认 FAILED）。"""
        self._on_abort = target

    def enter(self, state, ctx, note='', reset_retry=True):
        self.state = state
        self._generation += 1
        self._retry_at = 0.0
        self._state_enter_time = time.monotonic()
        if reset_retry:
            self._retry_count = 0
        self._log(f'STATE: {state.name}' + (f'  ({note})' if note else ''))
        cb = self._on_enter.get(state)
        if cb:
            cb(ctx)

    def elapsed(self) -> float:
        return time.monotonic() - self._state_enter_time

    def reset(self, ctx, to_state=None):
        self.state = None
        self._generation += 1
        self._retry_at = 0.0
        self._retry_count = 0
        if to_state is not None:
            self.enter(to_state, ctx)

    def tick(self, ctx):
        if self.state is None:
            return
        state = self.state
        if state not in self._handlers:
            return  # 终止态（如 IDLE）无 handler
        spec = self._specs.get(state)

        if self._retry_at:
            if time.monotonic() < self._retry_at:
                return
            self.enter(state, ctx, note='retry', reset_retry=False)
            return

        if spec and spec.timeout and self.elapsed() >= spec.timeout:
            if spec.on_timeout == 'retry' and self._schedule_retry(ctx, spec):
                return
            if spec.on_timeout != 'ignore':
                ctx.last_error = f'{state.name}: timeout ({spec.timeout:.1f}s)'
                self._log(ctx.last_error)
                self._do_transition(ctx, OUT_ABORTED)
                return

        generation = self._generation
        outcome = self._handlers[state](ctx)
        if generation != self._generation or outcome == OUT_RUNNING:
            return  # A stop/reset delivered during a service wait invalidates this tick.

        if outcome == OUT_RETRY:
            if self._schedule_retry(ctx, spec):
                return
            reason = ctx.last_error or 'step did not succeed'
            ctx.last_error = f'{state.name}: retry limit reached ({reason})'
            outcome = OUT_ABORTED
        self._do_transition(ctx, outcome)

    def _schedule_retry(self, ctx, spec):
        if self._retry_count >= spec.max_retries:
            return False
        self._retry_count += 1
        self._retry_at = time.monotonic() + 0.5
        self._log(f'RETRY {self.state.name} {self._retry_count}/{spec.max_retries}: '
                  f'{ctx.last_error}')
        return True

    def _do_transition(self, ctx, outcome):
        state = self.state
        target = (self._on_abort
                  if outcome == OUT_ABORTED and self._on_abort is not None
                  else self._transitions[state].get(outcome))
        if target is None:
            raise RuntimeError(f'no transition for {state.name}/{outcome}')
        if callable(target):
            target = target(ctx)
        if target is not None:
            self.enter(target, ctx, note=f'{outcome}')
