"""加载 config/*.yaml。

config 目录候选：
- 源码包目录下 config/（symlink-install 或直接跑源码时）
- ament share 目录下 config/（普通安装时）
"""
from pathlib import Path

import yaml

_SRC_ROOT = Path(__file__).resolve().parent.parent  # 包根（源码或 site-packages）

# config 目录候选：包根下 config（symlink-install / 源码）或 ament share 下 config
def _config_dir() -> Path:
    candidates = [_SRC_ROOT / 'config']
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory('car1_national_place')) / 'config')
    except Exception:
        pass
    for c in candidates:
        if c.is_dir():
            return c
    return candidates[0]


def load_config(name: str) -> dict:
    """按文件名从 config/ 加载 yaml。name 可带 .yaml 后缀。"""
    path = Path(name)
    if not path.is_absolute():
        path = _config_dir() / (name if name.endswith('.yaml') else name + '.yaml')
    return yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
