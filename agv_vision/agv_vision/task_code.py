"""旧包路径兼容入口；规则实现统一使用外层 task_code.py。"""

import importlib.util
from pathlib import Path

_source = Path(__file__).resolve().parent.parent / 'task_code.py'
_spec = importlib.util.spec_from_file_location('_agv_shared_task_code', _source)
_shared = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_shared)
parse_task_code = _shared.parse_task_code
turntable_task_slots = _shared.turntable_task_slots
