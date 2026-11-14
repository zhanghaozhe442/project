"""检查安装包包含轻量模型与独立入口，不执行构建或设备操作。"""
import os
from pathlib import Path
import runpy
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[2]


class RingModulePackagingTests(unittest.TestCase):
    def configuration(self):
        previous=Path.cwd()
        try:
            os.chdir(ROOT)
            with patch('setuptools.setup') as setup:
                runpy.run_path(os.environ.get('AGV_SETUP_PATH',str(ROOT/'setup.py')),run_name='package_check')
                return setup.call_args.kwargs
        finally:
            os.chdir(previous)

    def test_two_onnx_models_and_manifest_are_packaged(self):
        entries=dict(self.configuration()['data_files'])
        files=entries['share/agv_vision/ring_digit_cnn_v5']
        self.assertEqual({Path(f).name for f in files},{'digit_17.onnx','digit_83.onnx','manifest.json'})
        self.assertTrue(all((ROOT/f).is_file() for f in files))

    def test_standalone_entrypoint_uses_the_same_module_as_manual_node(self):
        self.assertIn('ring_process_cached_test = agv_vision.ring_process_task:main',
                      self.configuration()['entry_points']['console_scripts'])


if __name__=='__main__': unittest.main()
