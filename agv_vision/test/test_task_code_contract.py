"""二维码四组三位数的严格格式与规则验证，无相机、串口或ROS节点。"""

from itertools import permutations
import ast
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from agv_vision.task_code import parse_task_code
from agv_vision.qr_detector import QRDetector
from agv_vision.agv_vision.qr_detector import QRDetector as LegacyQRDetector


class TaskCodeContractTests(unittest.TestCase):
    def parsers(self):
        return (parse_task_code, QRDetector.parse_qr_data, LegacyQRDetector.parse_qr_data)

    def test_four_groups_have_exactly_the_specified_meanings(self):
        for parser in self.parsers():
            result = parser('412+321+214+312')
            self.assertTrue(result['parse_ok'])
            self.assertEqual(result['batch1_colors'], [4, 1, 2])
            self.assertEqual(result['batch1_positions'], [3, 2, 1])
            self.assertEqual(result['batch2_colors'], [2, 1, 4])
            self.assertEqual(result['batch2_positions'], [3, 1, 2])

    def test_malformed_codes_are_not_cleaned_truncated_or_padded(self):
        malformed = (None, 412, b'412+321+214+312', '', '412+321',
                     '41+321+214+312', '4129+321+214+312', '412+321+214',
                     '412+321+214+312+123', '4 12+321+214+312',
                     'abc412+321+214+312', '412+321+214+312xyz',
                     '４１２+321+214+312', '412＋321＋214＋312')
        for parser in self.parsers():
            for code in malformed:
                with self.subTest(parser=parser.__qualname__, code=code):
                    self.assertIsNone(parser(code))

    def test_invalid_colors_positions_and_batch_sets_are_rejected(self):
        invalid = ('012+321+210+312', '712+321+217+312', '411+321+114+312',
                   '412+111+214+312', '412+321+214+333', '412+321+215+312')
        for parser in self.parsers():
            for code in invalid:
                with self.subTest(parser=parser.__qualname__, code=code):
                    parsed = parser(code)
                    self.assertIsNotNone(parsed)
                    self.assertFalse(parsed['parse_ok'])
                    self.assertTrue(parsed['error'])

    def test_outer_line_endings_are_removed_but_internal_data_is_unchanged(self):
        result = parse_task_code(' \t412+321+214+312\r\n')
        self.assertTrue(result['parse_ok'])
        self.assertEqual(result['code'], '412+321+214+312')

    def test_all_order_and_position_permutations_are_accepted(self):
        orderings = list(permutations((1, 4, 6)))
        positions = list(permutations((1, 2, 3)))
        for c1 in orderings:
            for p1 in positions:
                for c2 in orderings:
                    for p2 in positions:
                        code = '+'.join(''.join(map(str, group)) for group in (c1, p1, c2, p2))
                        self.assertTrue(parse_task_code(code)['parse_ok'], code)

    def test_mock_qr_fields_use_the_same_validation_and_clear_stale_values(self):
        for relative in ('mock_vision_node.py', 'agv_vision/mock_vision_node.py'):
            path = Path(__file__).resolve().parents[1] / relative
            tree = ast.parse(path.read_text())
            cls = next(item for item in tree.body if isinstance(item, ast.ClassDef) and item.name == 'MockVisionNode')
            method = next(item for item in cls.body if isinstance(item, ast.FunctionDef) and item.name == '_fill_qr_fields')
            scope = {'parse_task_code': parse_task_code}
            exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), scope)
            result = SimpleNamespace()
            for code, valid in (('412+321+214+312', True), ('4129+321+214+312', False),
                                ('412+111+214+312', False), ('412+321', False)):
                scope['_fill_qr_fields'](SimpleNamespace(task_code=code), result)
                self.assertEqual(result.parse_ok, valid)
                self.assertEqual(result.batch1_colors, [4, 1, 2] if valid else [])


if __name__ == '__main__':
    unittest.main()
