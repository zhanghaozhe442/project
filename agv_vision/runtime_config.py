"""统一运行参数加载器：所有节点、launch 与独立脚本共用 config/agv_runtime.yaml。"""

from pathlib import Path
import yaml


_FALLBACK_CONFIG = {
    'ring_shift': {
        'process_3_to_1_dy_mm': -300.0,
        'storage_3_to_1_dx_mm': -300.0,
        'shift_ratio': 0.7,
        'shift_time_ds': 0,
        'shift_speed_mm_s': 500.0,
        'shift_equal_spacing_confirmed': True,
        'shift_missing_frames': 10,
        'shift_missing_sec': 1.0,
    },
    'ring_vision': {
        'ring_digit_backend': 'cnn',
        'ring_digit_model_dir': '',
        'ring_confirm_readings': 3,
        'ring_change_readings': 5,
        'ring_cache_sec': 3.0,
        'ring_digit_interval_sec': 0.1,
    },
    'startup_gate': {
        'require_screen_start': True,
        'require_mcu_heartbeat': False,
        'mcu_heartbeat_timeout_sec': 2.0,
        'mcu_ready_confirm_count': 3,
    },
    'task': {
        'task_code': '412+321+214+312',
        'tested_stack_roi': [0, 0, 640, 480],
        'tested_action_timeout_sec': 0.0,
        'nav_timeout_sec': 0.0,
        'qr_scan_timeout_sec': 6.0,
        'qr_min_consecutive': 2,
        'qr_search_step_mm': 50,
        'qr_search_max': 10,
    },
}


def find_runtime_config_path(base_dir=None):
    """查找 config/agv_runtime.yaml，优先源码目录，其次已安装 share 目录。"""
    candidates = []
    if base_dir is not None:
        candidates.append(Path(base_dir) / 'config' / 'agv_runtime.yaml')
    candidates.append(Path(__file__).resolve().parents[1] / 'config' / 'agv_runtime.yaml')
    for path in candidates:
        if path.is_file():
            return path
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = Path(get_package_share_directory('agv_vision')) / 'config' / 'agv_runtime.yaml'
        if installed.is_file():
            return installed
    except (ImportError, LookupError):
        pass
    return None


def load_runtime_config(base_dir=None):
    """加载合并后的运行配置字典。"""
    merged = {section: dict(values) for section, values in _FALLBACK_CONFIG.items()}
    path = find_runtime_config_path(base_dir=base_dir)
    if path is None:
        return merged
    with path.open('r', encoding='utf-8') as handle:
        loaded = yaml.safe_load(handle) or {}
    if not isinstance(loaded, dict):
        return merged
    for section, defaults in merged.items():
        section_data = loaded.get(section)
        if isinstance(section_data, dict):
            defaults.update(section_data)
    return merged


def get_section(section, keys=None, base_dir=None):
    """返回指定配置段的字典副本，可选过滤字段列表。"""
    data = load_runtime_config(base_dir=base_dir).get(section, {})
    if keys is None:
        return dict(data)
    return {key: data[key] for key in keys if key in data}
