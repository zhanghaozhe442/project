"""独立转盘四组比赛码与两组本地车槽配置的区别。"""

import contextlib
import importlib.util
import io
import os
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
import merge_turntable_loop_seq
import merge_turntable
from agv_vision.task_code import turntable_task_slots


class TurntableTaskContractTests(unittest.TestCase):
    def modules(self):
        path = Path(os.environ.get('AGV_AUDIT_A_SCRIPT', str(ROOT / 'a.py')))
        spec = importlib.util.spec_from_file_location('audit_legacy_turntable', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return (merge_turntable_loop_seq, merge_turntable, module)

    def test_full_code_selects_batch_color_order_and_sequential_car_slots(self):
        for module in self.modules():
            for batch, order in ((1, [4, 1, 2]), (2, [2, 1, 4])):
                for positions in ('123', '132', '213', '231', '312', '321'):
                    with self.subTest(module=module.__name__, batch=batch, positions=positions):
                        with contextlib.redirect_stdout(io.StringIO()):
                            args = module.parse_args(['--task', f'412+{positions}+214+{positions}',
                                                      '--batch', str(batch)])
                        self.assertEqual(args.order, order)
                        self.assertEqual(args.task_map, dict(zip(order, (1, 2, 3))))

    def test_two_groups_remain_an_explicit_local_car_slot_configuration(self):
        for module in self.modules():
            with contextlib.redirect_stdout(io.StringIO()):
                args = module.parse_args(['--task', '412+321', '--order', '4 1 2'])
            self.assertEqual(args.task_map, {4: 3, 1: 2, 2: 1})
            self.assertEqual(args.order, [4, 1, 2])

    def test_invalid_supplied_task_aborts_instead_of_using_a_default_color_map(self):
        bad = ('', '412xyz+321', '4129+321+214+312', '412+321+215+312',
               '411+321', '412+111', '412+321+214', '412+321+214+312extra')
        for module in self.modules():
            for task in bad:
                with self.subTest(module=module.__name__, task=task):
                    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                        with self.assertRaises(SystemExit) as error:
                            module.parse_args(['--task', task])
                    self.assertEqual(error.exception.code, 2)

    def test_slot_helper_rejects_an_unknown_batch(self):
        self.assertIsNone(turntable_task_slots('412+321+214+312', batch=3))


if __name__ == '__main__':
    unittest.main()
