"""检查系统 ros2 启动时仍使用 project Python，不启动 ROS 节点或设备。"""

import importlib.util
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import ExecuteProcess
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters


SOURCE_DIR = Path(__file__).resolve().parents[2]
LAUNCH_PATH = Path(os.environ.get('AGV_MANUAL_LAUNCH_PATH',
                                 str(SOURCE_DIR / 'launch/vision_manual.launch.py')))
spec = importlib.util.spec_from_file_location('manual_launch_runtime', LAUNCH_PATH)
manual = importlib.util.module_from_spec(spec)
spec.loader.exec_module(manual)


class ManualLaunchRuntimeTests(unittest.TestCase):
    def context(self, source=SOURCE_DIR, executable='', task_code='452+321+254+312'):
        context = LaunchContext()
        context.launch_configurations.update({
            'source_dir': str(source), 'serial_port': '/dev/ttyACM0',
            'baud_rate': '115200', 'main_camera_index': '2', 'qr_camera_index': '1',
            'use_qr_camera': 'false', 'enable_qr_scan': 'true',
            'task_code': task_code, 'nav_timeout_sec': '0.0',
            'skip_qr_wait': 'false', 'python_executable': executable,
        })
        return context

    def test_default_project_python_imports_ros_and_opencv5(self):
        executable = manual._resolve_python()
        self.assertIn('/envs/project/bin/python', executable)
        runtime = manual._check_python_runtime(executable)
        self.assertGreaterEqual(int(runtime['opencv'].split('.')[0]), 5)

    def test_system_opencv_is_rejected_before_nodes_start(self):
        with self.assertRaisesRegex(RuntimeError, 'OpenCV >= 5.0'):
            manual._launch_setup(self.context(executable='/usr/bin/python3'))

    def test_every_source_node_uses_project_interpreter_and_environment(self):
        context = self.context()
        processes = [action for action in manual._launch_setup(context)
                     if isinstance(action, ExecuteProcess)]
        self.assertEqual(len(processes), 3)
        for action in processes:
            args = [perform_substitutions(context, word) for word in action.cmd]
            self.assertEqual(args[0], manual._resolve_python())
            settings = {perform_substitutions(context, key): perform_substitutions(context, value)
                        for key, value in action.process_description.additional_env}
            self.assertEqual(settings['CONDA_DEFAULT_ENV'], 'project')
            self.assertTrue(settings['PATH'].startswith(str(Path(args[0]).parent)))
        camera_args = [perform_substitutions(context, word) for word in processes[1].cmd]
        for expected in ('main_camera_index:=2', 'frame_width:=640', 'frame_height:=480'):
            self.assertIn(expected, camera_args)
        manual_args = [perform_substitutions(context, word) for word in processes[-1].cmd]
        self.assertIn('ring_digit_backend:=cnn', manual_args)

    def test_installed_nodes_get_explicit_python_prefix(self):
        with tempfile.TemporaryDirectory() as directory:
            context = self.context(source=directory)
            nodes = [action for action in manual._launch_setup(context) if isinstance(action, Node)]
        self.assertEqual(len(nodes), 3)
        for node in nodes:
            self.assertEqual(perform_substitutions(context, node.process_description.prefix),
                             manual._resolve_python())
        camera_params = evaluate_parameters(context, nodes[1]._Node__parameters)[0]
        self.assertEqual((camera_params['frame_width'], camera_params['frame_height']), (640, 480))
        task_params = evaluate_parameters(context, nodes[-1]._Node__parameters)[0]
        self.assertEqual(task_params['ring_digit_backend'], 'cnn')

    def test_empty_launch_task_code_preserves_node_default(self):
        context = self.context(task_code='')
        processes = [action for action in manual._launch_setup(context)
                     if isinstance(action, ExecuteProcess)]
        args = [perform_substitutions(context, word) for word in processes[-1].cmd]
        self.assertFalse(any(arg.startswith('task_code:=') for arg in args))

    def test_ring_module_parameters_are_forwarded_to_manual_source_node(self):
        context=self.context()
        context.launch_configurations.update(ring_digit_backend='ocr',ring_digit_model_dir='/tmp/ring models',
                                             ring_confirm_readings='4',ring_change_readings='6',
                                             ring_cache_sec='4.5',ring_digit_interval_sec='0.2')
        processes=[action for action in manual._launch_setup(context) if isinstance(action,ExecuteProcess)]
        args=[perform_substitutions(context,word) for word in processes[-1].cmd]
        for expected in ('ring_digit_backend:=ocr','ring_confirm_readings:=4',
                         'ring_change_readings:=6','ring_cache_sec:=4.5','ring_digit_interval_sec:=0.2',
                         'ring_digit_model_dir:="/tmp/ring models"'):
            self.assertIn(expected,args)

    def test_installed_manual_node_gets_ring_parameters(self):
        with tempfile.TemporaryDirectory() as directory:
            context=self.context(source=directory)
            context.launch_configurations.update(ring_cache_sec='4.5')
            nodes=[action for action in manual._launch_setup(context) if isinstance(action,Node)]
            parameters=evaluate_parameters(context,nodes[-1]._Node__parameters)[0]
            self.assertEqual(parameters['ring_cache_sec'],4.5)

    def test_explicit_launch_task_code_overrides_node_default(self):
        context = self.context(task_code='412+321+214+312')
        processes = [action for action in manual._launch_setup(context)
                     if isinstance(action, ExecuteProcess)]
        args = [perform_substitutions(context, word) for word in processes[-1].cmd]
        self.assertIn('task_code:=412+321+214+312', args)

    def test_missing_explicit_python_reports_configuration_error(self):
        with self.assertRaisesRegex(RuntimeError, '找不到指定的 Python'):
            manual._resolve_python('/tmp/agv-no-such-python')

    def test_dependency_failure_reports_environment_details(self):
        failure = subprocess.CalledProcessError(1, ['python'], stderr='No module named cv_bridge')
        with patch.object(manual.subprocess, 'run', side_effect=failure):
            with self.assertRaisesRegex(RuntimeError, 'No module named cv_bridge'):
                manual._check_python_runtime('/tmp/project/bin/python3')

    def test_nx_tensorrt_runtime_accepts_opencv4_but_onnx_still_requires5(self):
        output = SimpleNamespace(stdout=json.dumps({'python': '/nx/python3', 'opencv': '4.11.0'}))
        with patch.object(manual.subprocess, 'run', return_value=output) as run:
            self.assertEqual(manual._check_python_runtime('/nx/python3', '/nx/best.engine')['opencv'], '4.11.0')
            self.assertIn('import tensorrt', run.call_args.args[0][-1])
            with self.assertRaisesRegex(RuntimeError, 'OpenCV >= 5.0'):
                manual._check_python_runtime('/nx/python3', '/nx/best.onnx')

    def test_model_override_reaches_source_and_installed_task(self):
        for installed in (False, True):
            with tempfile.TemporaryDirectory() as directory:
                context = self.context(source=directory if installed else SOURCE_DIR)
                context.launch_configurations['tested_model_path'] = '/nx/model path/best.engine'
                with patch.object(manual, '_check_python_runtime',
                                  return_value={'python': '/nx/python3', 'opencv': '4.11.0'}):
                    actions = manual._launch_setup(context)
                if installed:
                    nodes = [a for a in actions if isinstance(a, Node)]
                    params = evaluate_parameters(context, nodes[-1]._Node__parameters)[0]
                    self.assertEqual(params['tested_model_path'], '/nx/model path/best.engine')
                else:
                    processes = [a for a in actions if isinstance(a, ExecuteProcess)]
                    args = [perform_substitutions(context, w) for w in processes[-1].cmd]
                    self.assertIn('tested_model_path:="/nx/model path/best.engine"', args)


class HeartbeatLaunchTests(unittest.TestCase):
    def test_both_launches_forward_same_gate_to_bridge_and_task_in_both_modes(self):
        tested_spec = importlib.util.spec_from_file_location(
            'tested_launch_runtime', SOURCE_DIR / 'launch/vision_tested.launch.py')
        tested = importlib.util.module_from_spec(tested_spec)
        tested_spec.loader.exec_module(tested)
        for module in (manual, tested):
            for installed in (False, True):
                for overrides in ({}, {'require_screen_start': 'false',
                                      'require_mcu_heartbeat': 'true',
                                      'mcu_heartbeat_timeout_sec': '4.5',
                                      'mcu_ready_confirm_count': '5'}):
                    with self.subTest(launch=module.__name__, installed=installed, overrides=overrides):
                        with tempfile.TemporaryDirectory() as directory:
                            context = ManualLaunchRuntimeTests().context(
                                source=directory if installed else SOURCE_DIR)
                            context.launch_configurations.update(overrides)
                            with patch.object(manual, '_check_python_runtime',
                                              return_value={'python': 'test', 'opencv': '5.0'}):
                                actions = module._launch_setup(context)
                        expected = dict(require_screen_start=True, require_mcu_heartbeat=False, mcu_heartbeat_timeout_sec=2.0,
                                        mcu_ready_confirm_count=3) if not overrides else dict(
                                            require_screen_start=False, require_mcu_heartbeat=True, mcu_heartbeat_timeout_sec=4.5,
                                            mcu_ready_confirm_count=5)
                        if installed:
                            nodes = [a for a in actions if isinstance(a, Node)]
                            for node in (nodes[0], nodes[2]):
                                params = evaluate_parameters(context, node._Node__parameters)[0]
                                for key, value in expected.items():
                                    self.assertEqual(params[key], value)
                        else:
                            processes = [a for a in actions if isinstance(a, ExecuteProcess)]
                            for process in (processes[0], processes[2]):
                                args = [perform_substitutions(context, word) for word in process.cmd]
                                for key, value in expected.items():
                                    self.assertIn(f'{key}:={str(value).lower()}', args)


if __name__ == '__main__':
    unittest.main()
