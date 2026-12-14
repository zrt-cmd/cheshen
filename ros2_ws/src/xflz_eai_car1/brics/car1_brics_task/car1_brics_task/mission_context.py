"""任务运行上下文：userdata（状态间传递）+ 各能力封装引用。"""
from dataclasses import dataclass, field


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
    cube_idx: int = 0                                   # 当前块 0..2
    scan_index: int = 0                                 # SCAN_WAREHOUSES 内部扫描进度
    last_error: str = ''                                # 最近一次错误
    target_warehouse: str = ''
    place_step: int = 0
    parking_confirmed: bool = False
    parking_fallback: bool = False
    direct_place: bool = False
    resume_initial_pickup: bool = False
    pickup_arrived: bool = False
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
    stop_monitor: object = None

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
        self.cube_idx = 0
        self.scan_index = 0
        self.last_error = ''
        self.target_warehouse = ''
        self.place_step = 0
        self.parking_confirmed = False
        self.parking_fallback = False
        self.direct_place = False
        self.resume_initial_pickup = False
        self.pickup_arrived = False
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
        self.direct_place = False
        self.last_error = ''
