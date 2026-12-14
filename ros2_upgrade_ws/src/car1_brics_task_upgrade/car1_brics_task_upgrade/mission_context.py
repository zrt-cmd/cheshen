"""任务运行上下文：userdata（状态间传递）+ 各能力封装引用。"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .skills.pickup_sweep import PickupSweep


@dataclass
class PickupSearch:
    deadline: float
    sweep: PickupSweep | None = None
    stations: list = field(default_factory=list)
    station: tuple | None = None
    target: tuple | None = None
    verification_started: bool = False
    attempted_targets: list[tuple] = field(default_factory=list)
    refined_targets: list[tuple] = field(default_factory=list)


@dataclass
class MissionContext:
    # ---- userdata（状态间传递）----
    warehouse_map: dict = field(default_factory=dict)   # 仓库标签 -> waypoint 名
    cube_class: str = ''                                # "食品类"/"日用品类"/"电子产品类"
    cube_item: str = ''                                 # 物品名："苹果"/"鼠标"...
    cube_vlm_index: int = 0                             # 大类 index：日用品=1 食品=2 电子=3
    cube_yaw: float | None = None                               # 顶面边缘朝向（base_link 弧度），供 arm_joint5 对齐
    cube_pose: tuple = None                             # base_link (x,y,z)（LOCATE opencv 定位），None=用 preset
    cube_grasp_pose: tuple = None                       # base_link (x,y,z)（CLASSIFY 分类框反投影），优先于 cube_pose
    cube_front_x: float | None = None                   # 最近的方块顶面边缘在 base_link 下的 x
    cube_idx: int = 0                                   # 当前块 0..2
    scan_index: int = 0                                 # SCAN_WAREHOUSES 内部扫描进度
    last_error: str = ''                                # 最近一次错误
    target_warehouse: str = ''
    place_step: int = 0
    parking_confirmed: bool = False
    pickup_arrived: bool = False
    pickup_search: PickupSearch | None = None
    pending_pickups: list[int] | None = None
    deferred_pickups: set[int] = field(default_factory=set)
    missed_pickups: dict[int, str] = field(default_factory=dict)
    pickup_retries: int = 0
    retry_state: object = None
    retry_after: float = 0.0
    warehouse_sign_retries: int = 0
    warehouse_sign_samples: int = 0
    verified_pickup: dict | None = None
    grasp_feedback_pending: bool = False
    lift_step: int = 0
    warehouse_alignment: tuple | None = None
    sign_after_ns: int | None = None
    warehouse_scan_arrived: bool = False
    warehouse_scan_next: float = 0.0

    # ---- 能力封装（由 orchestrator 注入）----
    nav: object = None
    cube: object = None
    cube_locate: object = None
    cube_classify: object = None
    warehouse: object = None
    arm: object = None
    tts: object = None
    velocity_control: object = None
    warehouse_approach: object = None

    # ---- 运行开关 ----
    dry_run: bool = False

    def reset_mission(self):
        self.warehouse_map.clear()
        self.cube_class = ''
        self.cube_item = ''
        self.cube_vlm_index = 0
        self.cube_yaw = None
        self.cube_pose = None
        self.cube_grasp_pose = None
        self.cube_front_x = None
        self.cube_idx = 0
        self.scan_index = 0
        self.last_error = ''
        self.target_warehouse = ''
        self.place_step = 0
        self.parking_confirmed = False
        self.pickup_arrived = False
        self.pickup_search = None
        self.pending_pickups = None
        self.deferred_pickups.clear()
        self.missed_pickups.clear()
        self.pickup_retries = 0
        self.retry_state = None
        self.retry_after = 0.0
        self.warehouse_sign_retries = 0
        self.warehouse_sign_samples = 0
        self.verified_pickup = None
        self.grasp_feedback_pending = False
        self.lift_step = 0
        self.warehouse_alignment = None
        self.sign_after_ns = None
        self.warehouse_scan_arrived = False
        self.warehouse_scan_next = 0.0
        self._grasp_empty_retries = 0

    def reset_current_cube(self):
        """Clear per-cube recognition results before classification starts."""
        self.cube_class = ''
        self.cube_item = ''
        self.cube_vlm_index = 0
        self.cube_yaw = None
        self.target_warehouse = ''
        self.place_step = 0
        self.cube_grasp_pose = None
        self.cube_front_x = None
        self.last_error = ''
