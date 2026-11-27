#!/usr/bin/env python3
"""Minimal surgical patcher for NX: ONLY fixes the RING_SHIFT FAILED stuck bug."""

import base64
from datetime import datetime
from pathlib import Path
import shutil
import subprocess
import sys


def apply_patch(ws_root: Path, protocol_src: str, controller_src: str) -> None:
    src_root = ws_root / 'src' / 'agv_vision'
    if not src_root.is_dir():
        raise RuntimeError(f'NX source directory not found: {src_root}')

    targets = [
        'agv_vision/ring_shift_protocol.py',
        'agv_vision/ring_shift_controller.py',
        'agv_vision/serial_protocol.py',
        'agv_vision/task_manager_node_manual.py',
        'agv_vision/task_manager_node_tested.py',
        'agv_vision/ring_process_task.py',
        'test/test_ring_place.py',
        'test/test_stack_place.py',
    ]

    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    backup_dir = ws_root / f'backup_before_failed_fix_{stamp}'
    for rel in targets:
        f = src_root / rel
        if f.is_file():
            dst = backup_dir / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(f, dst)
    print(f'[BACKUP] Saved original files to {backup_dir}')

    # 1 & 2: ring_shift_protocol.py and ring_shift_controller.py
    (src_root / 'agv_vision/ring_shift_protocol.py').write_text(protocol_src, encoding='utf-8')
    (src_root / 'agv_vision/ring_shift_controller.py').write_text(controller_src, encoding='utf-8')
    print('[PATCH] Updated ring_shift_protocol.py and ring_shift_controller.py')

    # 3: serial_protocol.py (wire McuStatusMonitor for 0x25 normal recovery)
    sp_path = src_root / 'agv_vision/serial_protocol.py'
    sp_raw = sp_path.read_text(encoding='utf-8')
    nl = '\r\n' if '\r\n' in sp_raw else '\n'
    sp = sp_raw.replace('\r\n', '\n')
    if 'self.mcu_status_monitor = McuStatusMonitor()' not in sp:
        assert 'from agv_vision.mcu_heartbeat import decode_heartbeat' in sp, 'serial_protocol import mismatch'
        sp = sp.replace(
            'from agv_vision.mcu_heartbeat import decode_heartbeat',
            'from agv_vision.mcu_heartbeat import McuStatusMonitor, decode_heartbeat',
            1,
        )
        assert '        self.init_ring_shift()\n' in sp, 'serial_protocol init mismatch'
        sp = sp.replace(
            '        self.init_ring_shift()\n',
            '        self.init_ring_shift()\n        self.mcu_status_monitor = McuStatusMonitor()\n',
            1,
        )
        assert '        self.ring_shift_channel.link_changed()\n' in sp, 'serial_protocol disconnect mismatch'
        sp = sp.replace(
            '        self.ring_shift_channel.link_changed()\n',
            '        self.ring_shift_channel.link_changed()\n        self.mcu_status_monitor.disconnect()\n',
            1,
        )
        assert '                    self.last_mcu_heartbeat = heartbeat\n' in sp, 'serial_protocol rx mismatch'
        sp = sp.replace(
            '                    self.last_mcu_heartbeat = heartbeat\n',
            '                    self.last_mcu_heartbeat = heartbeat\n'
            '                    self.mcu_status_monitor.observe(heartbeat, link_session=self.ring_shift_session)\n',
            1,
        )
        sp_path.write_text(sp.replace('\n', nl), encoding='utf-8')
        print('[PATCH] Updated serial_protocol.py')
    else:
        print('[SKIP] serial_protocol.py already patched')

    # 4 & 5: task_manager_node_manual.py and task_manager_node_tested.py
    old_step_gate = (
        "        controller = getattr(flow, 'view_search', None)\n"
        "        if controller is not None and controller.pending is not None:\n"
        "            gate_visual(flow, getattr(flow, 'target_ring', None), {}, self.protocol, True)\n"
        "            self._consumed_frame = self._frame_number\n"
        "            self._publish_status(controller.reason)\n"
        "            return\n"
    )
    new_step_gate = (
        "        controller = getattr(flow, 'view_search', None)\n"
        "        if controller is not None and (\n"
        "            controller.pending is not None or controller.state in ('FAILED', 'ERROR', 'RECOVERY')\n"
        "        ):\n"
        "            gate_visual(flow, getattr(flow, 'target_ring', None), {}, self.protocol, True)\n"
        "            if getattr(controller, 'resumed', False):\n"
        "                self._consumed_frame = self._frame_number\n"
        "                if callable(getattr(self, 'get_clock', None)):\n"
        "                    self.protocol.ring_shift_channel.done_stamp_ns = self.get_clock().now().nanoseconds\n"
        "                self._publish_status(controller.reason)\n"
        "                return\n"
        "            if controller.pending is not None or controller.state in ('FAILED', 'ERROR', 'RECOVERY'):\n"
        "                self._consumed_frame = self._frame_number\n"
        "                self._publish_status(controller.reason)\n"
        "                return\n"
    )
    for rel in ('agv_vision/task_manager_node_manual.py', 'agv_vision/task_manager_node_tested.py'):
        p = src_root / rel
        raw = p.read_text(encoding='utf-8')
        line_end = '\r\n' if '\r\n' in raw else '\n'
        txt = raw.replace('\r\n', '\n')
        if "controller.state in ('FAILED', 'ERROR', 'RECOVERY')" not in txt:
            assert old_step_gate in txt, f'{rel} _step_stage target block not found'
            txt = txt.replace(old_step_gate, new_step_gate, 1)
            p.write_text(txt.replace('\n', line_end), encoding='utf-8')
            print(f'[PATCH] Updated {rel}')
        else:
            print(f'[SKIP] {rel} already patched')

    # 6: ring_process_task.py (preserve NX's exact version, only patch FAILED wait check)
    rpt_path = src_root / 'agv_vision/ring_process_task.py'
    rpt_raw = rpt_path.read_text(encoding='utf-8')
    rpt_nl = '\r\n' if '\r\n' in rpt_raw else '\n'
    rpt = rpt_raw.replace('\r\n', '\n')
    if "('FAILED','ERROR','RECOVERY')" not in rpt:
        old_grab_v1 = (
            "        if search is not None and (search.pending is not None or search.state in ('ERROR','RECOVERY')):\n"
            "            self._search_missing_target({})\n"
            "            return\n"
        )
        new_grab_v1 = (
            "        if search is not None and (search.pending is not None or search.state in ('FAILED','ERROR','RECOVERY')):\n"
            "            self._search_missing_target({})\n"
            "            if search.pending is not None or search.state in ('FAILED','ERROR','RECOVERY'):\n"
            "                return\n"
        )
        old_grab_v2 = (
            "        if search is not None and (search.pending is not None or search.state in ('ERROR','RECOVERY')):\n"
            "            self._search_missing_target({})\n"
            "            self._check_timeout('抓取')\n"
            "            return\n"
        )
        new_grab_v2 = (
            "        if search is not None and (search.pending is not None or search.state in ('FAILED','ERROR','RECOVERY')):\n"
            "            self._search_missing_target({})\n"
            "            if search.pending is not None or search.state in ('FAILED','ERROR','RECOVERY'):\n"
            "                self._check_timeout('抓取')\n"
            "                return\n"
        )
        if old_grab_v1 in rpt:
            rpt = rpt.replace(old_grab_v1, new_grab_v1, 1)
        elif old_grab_v2 in rpt:
            rpt = rpt.replace(old_grab_v2, new_grab_v2, 1)
        else:
            raise AssertionError('ring_process_task step_grab target not found')

        old_frame_v1 = (
            "        if self.view_search.pending is not None or self.view_search.state in ('ERROR','RECOVERY'):\n"
            "            self._search_missing_target({})\n"
            "            return False\n"
        )
        new_frame_v1 = (
            "        if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):\n"
            "            self._search_missing_target({})\n"
            "            if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):\n"
            "                return False\n"
        )
        old_frame_v2 = (
            "        if self.view_search.pending is not None or self.view_search.state in ('ERROR','RECOVERY'):\n"
            "            self._search_missing_target({})\n"
            "            self._check_timeout(tag)\n"
            "            if self.phase==legacy.PHASE_DONE:\n"
            "                raise RuntimeError('粗加工等待当前件0x43超时，粗移状态阻塞')\n"
            "            return False\n"
        )
        new_frame_v2 = (
            "        if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):\n"
            "            self._search_missing_target({})\n"
            "            if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):\n"
            "                self._check_timeout(tag)\n"
            "                if self.phase==legacy.PHASE_DONE:\n"
            "                    raise RuntimeError('粗加工等待当前件0x43超时，粗移状态阻塞')\n"
            "                return False\n"
        )
        if old_frame_v1 in rpt:
            rpt = rpt.replace(old_frame_v1, new_frame_v1, 1)
        elif old_frame_v2 in rpt:
            rpt = rpt.replace(old_frame_v2, new_frame_v2, 1)
        else:
            raise AssertionError('ring_process_task step_frame target not found')

        rpt_path.write_text(rpt.replace('\n', rpt_nl), encoding='utf-8')
        print('[PATCH] Updated ring_process_task.py')
    else:
        print('[SKIP] ring_process_task.py already patched')

    # 7: test/test_ring_place.py (and installed share copy if non-symlink)
    for trp_path in (
        src_root / 'test/test_ring_place.py',
        ws_root / 'install/agv_vision/share/agv_vision/tested_scripts/test_ring_place.py',
    ):
        if not trp_path.is_file() or trp_path.is_symlink():
            continue
        raw = trp_path.read_text(encoding='utf-8')
        ln = '\r\n' if '\r\n' in raw else '\n'
        txt = raw.replace('\r\n', '\n')
        if "('FAILED','ERROR','RECOVERY')" not in txt:
            old_rp_v1 = (
                "        if self.view_search.pending is not None or self.view_search.state in ('ERROR','RECOVERY'):\n"
                "            gate_visual(self,self.target_ring,{},self.stm32,True)\n"
                "            return False\n"
            )
            new_rp_v1 = (
                "        if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):\n"
                "            gate_visual(self,self.target_ring,{},self.stm32,True)\n"
                "            if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):\n"
                "                return False\n"
            )
            old_rp_v2 = (
                "        if self.view_search.pending is not None or self.view_search.state in ('ERROR','RECOVERY'):\n"
                "            gate_visual(self,self.target_ring,{},self.stm32,True)\n"
                "            if (self.args.timeout > 0 and self._send_t0 is not None\n"
                "                    and time.time() - self._send_t0 > self.args.timeout):\n"
                "                raise RuntimeError('暂存区等待当前件0x43超时，粗移状态阻塞')\n"
                "            return False\n"
            )
            new_rp_v2 = (
                "        if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):\n"
                "            gate_visual(self,self.target_ring,{},self.stm32,True)\n"
                "            if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):\n"
                "                if (self.args.timeout > 0 and self._send_t0 is not None\n"
                "                        and time.time() - self._send_t0 > self.args.timeout):\n"
                "                    raise RuntimeError('暂存区等待当前件0x43超时，粗移状态阻塞')\n"
                "                return False\n"
            )
            if old_rp_v1 in txt:
                txt = txt.replace(old_rp_v1, new_rp_v1, 1)
            elif old_rp_v2 in txt:
                txt = txt.replace(old_rp_v2, new_rp_v2, 1)
            else:
                raise AssertionError(f'{trp_path} target not found')
            trp_path.write_text(txt.replace('\n', ln), encoding='utf-8')
            print(f'[PATCH] Updated {trp_path}')

    # 8: test/test_stack_place.py (and installed share copy if non-symlink)
    for tsp_path in (
        src_root / 'test/test_stack_place.py',
        ws_root / 'install/agv_vision/share/agv_vision/tested_scripts/test_stack_place.py',
    ):
        if not tsp_path.is_file() or tsp_path.is_symlink():
            continue
        raw = tsp_path.read_text(encoding='utf-8')
        ln = '\r\n' if '\r\n' in raw else '\n'
        txt = raw.replace('\r\n', '\n')
        if "('FAILED','ERROR','RECOVERY')" not in txt:
            old_sp = (
                "        if self.view_search.pending is not None or self.view_search.state in ('ERROR','RECOVERY'):\n"
                "            gate_visual(self,self.target_ring,{},self.protocol,True)\n"
                "            return\n"
            )
            new_sp = (
                "        if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):\n"
                "            gate_visual(self,self.target_ring,{},self.protocol,True)\n"
                "            if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):\n"
                "                return\n"
            )
            assert old_sp in txt, f'{tsp_path} target not found'
            txt = txt.replace(old_sp, new_sp, 1)
            tsp_path.write_text(txt.replace('\n', ln), encoding='utf-8')
            print(f'[PATCH] Updated {tsp_path}')

    # Also update install/agv_vision Python package files if install/ used copies instead of symlinks
    install_pkg_candidates = list((ws_root / 'install/agv_vision').glob('lib/python*/site-packages/agv_vision'))
    for pkg_dir in install_pkg_candidates:
        if pkg_dir.is_dir() and not pkg_dir.is_symlink():
            for name in (
                'ring_shift_protocol.py',
                'ring_shift_controller.py',
                'serial_protocol.py',
                'task_manager_node_manual.py',
                'task_manager_node_tested.py',
                'ring_process_task.py',
            ):
                dst = pkg_dir / name
                if dst.is_file() and not dst.is_symlink():
                    shutil.copy2(src_root / 'agv_vision' / name, dst)
                    print(f'[PATCH] Synced non-symlink install copy {dst}')



PROTO_B64 = 'IiIi546v6Ze057KX56e7djHvvJrni6znq4sweDIz6K+35rGCLzB4MjTnirbmgIHvvIzkuI3lpI3nlKgweDM5LzB4NDPlrozmiJDkv6Hlj7fjgIIiIiIKCmZyb20gY29sbGVjdGlvbnMgaW1wb3J0IGRlcXVlCmZyb20gZGF0YWNsYXNzZXMgaW1wb3J0IGRhdGFjbGFzcwppbXBvcnQgbWF0aAppbXBvcnQganNvbgppbXBvcnQgc3RydWN0CmZyb20gdGhyZWFkaW5nIGltcG9ydCBMb2NrCgoKV0FJVF9UQUlMLCBSVU5OSU5HLCBET05FLCBSRUpFQ1RFRCwgRkFJTEVELCBDQU5DRUxMRUQgPSByYW5nZSgxLCA3KQpTVEFURV9OQU1FUyA9IHsxOiAnV0FJVF9UQUlMJywgMjogJ1JVTk5JTkcnLCAzOiAnRE9ORScsIDQ6ICdSRUpFQ1RFRCcsIDU6ICdGQUlMRUQnLCA2OiAnQ0FOQ0VMTEVEJ30KCgpkZWYgZW5jb2RlX3Jpbmdfc2hpZnQoZHhfbW0sIGR5X21tLCB0aW1lX2RzLCByZXF1ZXN0X2lkKToKICAgIGlmIGFueShpc2luc3RhbmNlKHYsIGJvb2wpIG9yIG5vdCBpc2luc3RhbmNlKHYsIChpbnQsIGZsb2F0KSkgb3Igbm90IG1hdGguaXNmaW5pdGUodikKICAgICAgICAgICBmb3IgdiBpbiAoZHhfbW0sIGR5X21tKSk6CiAgICAgICAgcmFpc2UgVmFsdWVFcnJvcigncmluZyBzaGlmdCBkaXNwbGFjZW1lbnQgbXVzdCBiZSBmaW5pdGUnKQogICAgZHgsIGR5ID0gcm91bmQoZHhfbW0pLCByb3VuZChkeV9tbSkKICAgIGlmIG5vdCBhbGwoLTMyNzY4IDw9IHZhbHVlIDw9IDMyNzY3IGZvciB2YWx1ZSBpbiAoZHgsIGR5KSk6CiAgICAgICAgcmFpc2UgVmFsdWVFcnJvcigncmluZyBzaGlmdCBkaXNwbGFjZW1lbnQgZXhjZWVkcyBpbnQxNicpCiAgICBpZiB0eXBlKHRpbWVfZHMpIGlzIG5vdCBpbnQgb3Igbm90IDAgPD0gdGltZV9kcyA8PSAyNTU6CiAgICAgICAgcmFpc2UgVmFsdWVFcnJvcigncmluZyBzaGlmdCB0aW1lX2RzIG11c3QgYmUgdWludDgnKQogICAgaWYgdHlwZShyZXF1ZXN0X2lkKSBpcyBub3QgaW50IG9yIG5vdCAxIDw9IHJlcXVlc3RfaWQgPD0gMjU1OgogICAgICAgIHJhaXNlIFZhbHVlRXJyb3IoJ3Jpbmcgc2hpZnQgcmVxdWVzdF9pZCBtdXN0IGJlIDEuLjI1NScpCiAgICBpZiAoZHggPT0gMCkgPT0gKGR5ID09IDApIG9yIG1hdGguaHlwb3QoZHgsIGR5KSA+IDYwMDoKICAgICAgICByYWlzZSBWYWx1ZUVycm9yKCdyaW5nIHNoaWZ0IHJlcXVpcmVzIG9uZSBub256ZXJvIGZpZWxkIGF4aXMgYW5kIGF0IG1vc3QgNjAwbW0nKQogICAgYm9keSA9IGJ5dGVzKFsweDIzXSkgKyBzdHJ1Y3QucGFjaygnPGhoQkInLCBkeCwgZHksIHRpbWVfZHMsIHJlcXVlc3RfaWQpCiAgICBjaGVja3N1bSA9IDAKICAgIGZvciB2YWx1ZSBpbiBib2R5OgogICAgICAgIGNoZWNrc3VtIF49IHZhbHVlCiAgICByZXR1cm4gYnl0ZXMoWzB4MzldKSArIGJvZHkgKyBieXRlcyhbY2hlY2tzdW0sIDB4ZmZdKQoKCkBkYXRhY2xhc3MoZnJvemVuPVRydWUpCmNsYXNzIFJpbmdTaGlmdFN0YXR1czoKICAgIHJlcXVlc3RfaWQ6IGludAogICAgc3RhdGU6IGludAogICAgcmVhc29uOiBpbnQKICAgIHpvbmU6IGludAoKICAgIGRlZiBfX3Bvc3RfaW5pdF9fKHNlbGYpOgogICAgICAgIGlmIChhbnkodHlwZSh2YWx1ZSkgaXMgbm90IGludCBmb3IgdmFsdWUgaW4gKHNlbGYucmVxdWVzdF9pZCwgc2VsZi5zdGF0ZSwgc2VsZi5yZWFzb24sIHNlbGYuem9uZSkpCiAgICAgICAgICAgICAgICBvciBub3QgMSA8PSBzZWxmLnJlcXVlc3RfaWQgPD0gMjU1IG9yIHNlbGYuc3RhdGUgbm90IGluIFNUQVRFX05BTUVTCiAgICAgICAgICAgICAgICBvciBzZWxmLnpvbmUgbm90IGluICgzLCA0KSBvciBub3QgMCA8PSBzZWxmLnJlYXNvbiA8PSAxMAogICAgICAgICAgICAgICAgb3IgKHNlbGYuc3RhdGUgPD0gRE9ORSBhbmQgc2VsZi5yZWFzb24gIT0gMCkKICAgICAgICAgICAgICAgIG9yIChzZWxmLnN0YXRlID49IFJFSkVDVEVEIGFuZCBzZWxmLnJlYXNvbiA9PSAwKSk6CiAgICAgICAgICAgIHJhaXNlIFZhbHVlRXJyb3IoJ2ludmFsaWQgUklOR19TSElGVF9TVEFUVVMgZmllbGRzJykKCgpkZWYgZGVjb2RlX3Jpbmdfc2hpZnRfc3RhdHVzKGZyYW1lKToKICAgIHJhdyA9IGJ5dGVzKGZyYW1lKQogICAgaWYgbGVuKHJhdykgIT0gMTAgb3IgcmF3WzoyXSAhPSBiJ1x4MzlceDI0JyBvciByYXdbLTFdICE9IDB4ZmYgb3IgcmF3WzY6OF0gIT0gYidcMFwwJzoKICAgICAgICByYWlzZSBWYWx1ZUVycm9yKCdpbnZhbGlkIFJJTkdfU0hJRlRfU1RBVFVTIGZyYW1lJykKICAgIGNoZWNrc3VtID0gMAogICAgZm9yIHZhbHVlIGluIHJhd1sxOjhdOgogICAgICAgIGNoZWNrc3VtIF49IHZhbHVlCiAgICBpZiBjaGVja3N1bSAhPSByYXdbOF06CiAgICAgICAgcmFpc2UgVmFsdWVFcnJvcignaW52YWxpZCBSSU5HX1NISUZUX1NUQVRVUyBjaGVja3N1bScpCiAgICByZXR1cm4gUmluZ1NoaWZ0U3RhdHVzKCpyYXdbMjo2XSkKCgpjbGFzcyBSaW5nU2hpZnRDaGFubmVsOgogICAgZGVmIF9faW5pdF9fKHNlbGYpOgogICAgICAgIHNlbGYubG9jayA9IExvY2soKQogICAgICAgIHNlbGYuc2VxdWVuY2UgPSAwCiAgICAgICAgc2VsZi5zZXNzaW9uID0gMAogICAgICAgIHNlbGYucGVuZGluZyA9IE5vbmUKICAgICAgICBzZWxmLndhaXRpbmdfcmVxdWVzdCA9IE5vbmUKICAgICAgICBzZWxmLmxhc3RfdGVybWluYWwgPSBOb25lCiAgICAgICAgc2VsZi5ldmVudHMgPSBkZXF1ZShtYXhsZW49MzIpCiAgICAgICAgc2VsZi5ibG9ja192aXN1YWwgPSBGYWxzZQogICAgICAgIHNlbGYucmVjb3ZlcnlfcmVxdWlyZWQgPSBGYWxzZQogICAgICAgIHNlbGYuZG9uZV9zdGFtcF9ucyA9IDAKCiAgICBkZWYgYWxsb2NhdGUoc2VsZik6CiAgICAgICAgd2l0aCBzZWxmLmxvY2s6CiAgICAgICAgICAgIHNlbGYuc2VxdWVuY2UgPSBzZWxmLnNlcXVlbmNlICUgMjU1ICsgMQogICAgICAgICAgICByZXR1cm4gc2VsZi5zZXF1ZW5jZQoKICAgIGRlZiBiZWdpbihzZWxmLCBwYWNrZXQpOgogICAgICAgIHBhcmFtcyA9IHN0cnVjdC51bnBhY2soJzxoaEJCJywgcGFja2V0WzI6OF0pCiAgICAgICAgd2l0aCBzZWxmLmxvY2s6CiAgICAgICAgICAgIGlmIHNlbGYucmVjb3ZlcnlfcmVxdWlyZWQ6CiAgICAgICAgICAgICAgICByYWlzZSBSdW50aW1lRXJyb3IoJ3Jpbmcgc2hpZnQgcmVjb25uZWN0IHJlcXVpcmVzIG1hbnVhbCByZWNvdmVyeScpCiAgICAgICAgICAgIGlmIHNlbGYucGVuZGluZyBpcyBub3QgTm9uZSBhbmQgc2VsZi5wZW5kaW5nICE9IHBhcmFtczoKICAgICAgICAgICAgICAgIHJhaXNlIFJ1bnRpbWVFcnJvcignYW5vdGhlciByaW5nIHNoaWZ0IGlzIHBlbmRpbmcsIG9yIHJlcXVlc3QgcGF5bG9hZCBjaGFuZ2VkJykKICAgICAgICAgICAgaWYgc2VsZi5wZW5kaW5nIGlzIE5vbmUgYW5kIHNlbGYubGFzdF90ZXJtaW5hbCBpcyBub3QgTm9uZSBhbmQgc2VsZi5sYXN0X3Rlcm1pbmFsWzBdWzNdID09IHBhcmFtc1szXToKICAgICAgICAgICAgICAgIHJhaXNlIFJ1bnRpbWVFcnJvcignY2Fubm90IHJlcGxheSBhIHRlcm1pbmFsIHJpbmcgc2hpZnQgcmVxdWVzdCcpCiAgICAgICAgICAgIHNlbGYud2FpdGluZ19yZXF1ZXN0ID0gTm9uZQogICAgICAgICAgICBzZWxmLnBlbmRpbmcgPSBwYXJhbXMKICAgICAgICAgICAgc2VsZi5ibG9ja192aXN1YWwgPSBUcnVlCgogICAgZGVmIHB1c2goc2VsZiwgc3RhdHVzLCBzdGFtcF9ucz0wKToKICAgICAgICB3aXRoIHNlbGYubG9jazoKICAgICAgICAgICAgaWYgc2VsZi5wZW5kaW5nIGlzIG5vdCBOb25lOgogICAgICAgICAgICAgICAgaWYgc3RhdHVzLnJlcXVlc3RfaWQgIT0gc2VsZi5wZW5kaW5nWzNdOgogICAgICAgICAgICAgICAgICAgIHJldHVybiBGYWxzZQogICAgICAgICAgICAgICAgem9uZSA9IDMgaWYgc2VsZi5wZW5kaW5nWzBdID09IDAgZWxzZSA0CiAgICAgICAgICAgICAgICBpZiBzdGF0dXMuem9uZSAhPSB6b25lOgogICAgICAgICAgICAgICAgICAgIHJldHVybiBGYWxzZQogICAgICAgICAgICAgICAgc2VsZi5ldmVudHMuYXBwZW5kKHN0YXR1cykKICAgICAgICAgICAgICAgIGlmIHN0YXR1cy5zdGF0ZSA+PSBET05FOgogICAgICAgICAgICAgICAgICAgIHNlbGYubGFzdF90ZXJtaW5hbCA9IChzZWxmLnBlbmRpbmcsIHN0YXR1cykKICAgICAgICAgICAgICAgICAgICBpZiBzdGF0dXMuc3RhdGUgPT0gRE9ORToKICAgICAgICAgICAgICAgICAgICAgICAgc2VsZi5wZW5kaW5nID0gTm9uZQogICAgICAgICAgICAgICAgICAgICAgICBzZWxmLmRvbmVfc3RhbXBfbnMgPSBzdGFtcF9ucwogICAgICAgICAgICAgICAgICAgIGVsaWYgc3RhdHVzLnN0YXRlID09IEZBSUxFRDoKICAgICAgICAgICAgICAgICAgICAgICAgc2VsZi53YWl0aW5nX3JlcXVlc3QgPSBzZWxmLnBlbmRpbmcKICAgICAgICAgICAgICAgICAgICAgICAgc2VsZi5wZW5kaW5nID0gTm9uZQogICAgICAgICAgICAgICAgICAgICAgICBzZWxmLmJsb2NrX3Zpc3VhbCA9IFRydWUKICAgICAgICAgICAgICAgICAgICBlbGlmIHN0YXR1cy5zdGF0ZSA9PSBSRUpFQ1RFRCBhbmQgc3RhdHVzLnJlYXNvbiAhPSA3OgogICAgICAgICAgICAgICAgICAgICAgICBzZWxmLnBlbmRpbmcgPSBOb25lCiAgICAgICAgICAgICAgICAgICAgICAgIHNlbGYuYmxvY2tfdmlzdWFsID0gRmFsc2UKICAgICAgICAgICAgICAgICAgICBlbHNlOgogICAgICAgICAgICAgICAgICAgICAgICBzZWxmLnBlbmRpbmcgPSBOb25lCiAgICAgICAgICAgICAgICAgICAgICAgIHNlbGYuYmxvY2tfdmlzdWFsID0gVHJ1ZQogICAgICAgICAgICAgICAgcmV0dXJuIFRydWUKICAgICAgICAgICAgaWYgc2VsZi53YWl0aW5nX3JlcXVlc3QgaXMgbm90IE5vbmU6CiAgICAgICAgICAgICAgICBpZiBzdGF0dXMucmVxdWVzdF9pZCAhPSBzZWxmLndhaXRpbmdfcmVxdWVzdFszXToKICAgICAgICAgICAgICAgICAgICByZXR1cm4gRmFsc2UKICAgICAgICAgICAgICAgIHpvbmUgPSAzIGlmIHNlbGYud2FpdGluZ19yZXF1ZXN0WzBdID09IDAgZWxzZSA0CiAgICAgICAgICAgICAgICBpZiBzdGF0dXMuem9uZSAhPSB6b25lOgogICAgICAgICAgICAgICAgICAgIHJldHVybiBGYWxzZQogICAgICAgICAgICAgICAgc2VsZi5ldmVudHMuYXBwZW5kKHN0YXR1cykKICAgICAgICAgICAgICAgIGlmIHN0YXR1cy5zdGF0ZSBpbiAoV0FJVF9UQUlMLCBSVU5OSU5HKToKICAgICAgICAgICAgICAgICAgICBzZWxmLnBlbmRpbmcgPSBzZWxmLndhaXRpbmdfcmVxdWVzdAogICAgICAgICAgICAgICAgICAgIHNlbGYud2FpdGluZ19yZXF1ZXN0ID0gTm9uZQogICAgICAgICAgICAgICAgICAgIHNlbGYuYmxvY2tfdmlzdWFsID0gVHJ1ZQogICAgICAgICAgICAgICAgZWxpZiBzdGF0dXMuc3RhdGUgPT0gRE9ORToKICAgICAgICAgICAgICAgICAgICBzZWxmLmxhc3RfdGVybWluYWwgPSAoc2VsZi53YWl0aW5nX3JlcXVlc3QsIHN0YXR1cykKICAgICAgICAgICAgICAgICAgICBzZWxmLndhaXRpbmdfcmVxdWVzdCA9IE5vbmUKICAgICAgICAgICAgICAgICAgICBzZWxmLmRvbmVfc3RhbXBfbnMgPSBzdGFtcF9ucwogICAgICAgICAgICAgICAgICAgIHNlbGYuYmxvY2tfdmlzdWFsID0gVHJ1ZQogICAgICAgICAgICAgICAgZWxpZiBzdGF0dXMuc3RhdGUgPT0gUkVKRUNURUQgYW5kIHN0YXR1cy5yZWFzb24gIT0gNzoKICAgICAgICAgICAgICAgICAgICBzZWxmLmxhc3RfdGVybWluYWwgPSAoc2VsZi53YWl0aW5nX3JlcXVlc3QsIHN0YXR1cykKICAgICAgICAgICAgICAgICAgICBzZWxmLndhaXRpbmdfcmVxdWVzdCA9IE5vbmUKICAgICAgICAgICAgICAgICAgICBzZWxmLmJsb2NrX3Zpc3VhbCA9IEZhbHNlCiAgICAgICAgICAgICAgICBlbHNlOgogICAgICAgICAgICAgICAgICAgIHNlbGYubGFzdF90ZXJtaW5hbCA9IChzZWxmLndhaXRpbmdfcmVxdWVzdCwgc3RhdHVzKQogICAgICAgICAgICAgICAgICAgIGlmIHN0YXR1cy5zdGF0ZSAhPSBGQUlMRUQ6CiAgICAgICAgICAgICAgICAgICAgICAgIHNlbGYud2FpdGluZ19yZXF1ZXN0ID0gTm9uZQogICAgICAgICAgICAgICAgICAgIHNlbGYuYmxvY2tfdmlzdWFsID0gVHJ1ZQogICAgICAgICAgICAgICAgcmV0dXJuIFRydWUKICAgICAgICAgICAgaWYgc3RhdHVzLnN0YXRlID09IEZBSUxFRDoKICAgICAgICAgICAgICAgIHNlbGYuZXZlbnRzLmFwcGVuZChzdGF0dXMpCiAgICAgICAgICAgICAgICByZXR1cm4gVHJ1ZQogICAgICAgICAgICByZXR1cm4gRmFsc2UKCiAgICBkZWYgcG9wKHNlbGYpOgogICAgICAgIHdpdGggc2VsZi5sb2NrOgogICAgICAgICAgICBldmVudHMgPSBsaXN0KHNlbGYuZXZlbnRzKQogICAgICAgICAgICBzZWxmLmV2ZW50cy5jbGVhcigpCiAgICAgICAgICAgIHJldHVybiBldmVudHMKCiAgICBkZWYgbGlua19jaGFuZ2VkKHNlbGYpOgogICAgICAgIHdpdGggc2VsZi5sb2NrOgogICAgICAgICAgICBzZWxmLnNlc3Npb24gKz0gMQogICAgICAgICAgICBpZiBzZWxmLnBlbmRpbmcgaXMgbm90IE5vbmUgb3Igc2VsZi53YWl0aW5nX3JlcXVlc3QgaXMgbm90IE5vbmUgb3Igc2VsZi5ibG9ja192aXN1YWw6CiAgICAgICAgICAgICAgICBzZWxmLnJlY292ZXJ5X3JlcXVpcmVkID0gVHJ1ZQogICAgICAgICAgICAgICAgc2VsZi5ibG9ja192aXN1YWwgPSBUcnVlCiAgICAgICAgICAgIHNlbGYucGVuZGluZyA9IE5vbmUKICAgICAgICAgICAgc2VsZi53YWl0aW5nX3JlcXVlc3QgPSBOb25lCiAgICAgICAgICAgIHNlbGYuZXZlbnRzLmNsZWFyKCkKCiAgICBkZWYgcmVsZWFzZShzZWxmLCByZXF1ZXN0X2lkKToKICAgICAgICB3aXRoIHNlbGYubG9jazoKICAgICAgICAgICAgaWYgKG5vdCBzZWxmLnJlY292ZXJ5X3JlcXVpcmVkIGFuZCBzZWxmLmxhc3RfdGVybWluYWwgaXMgbm90IE5vbmUKICAgICAgICAgICAgICAgICAgICBhbmQgc2VsZi5sYXN0X3Rlcm1pbmFsWzFdLnJlcXVlc3RfaWQgPT0gcmVxdWVzdF9pZAogICAgICAgICAgICAgICAgICAgIGFuZCBzZWxmLmxhc3RfdGVybWluYWxbMV0uc3RhdGUgPT0gRE9ORSk6CiAgICAgICAgICAgICAgICBzZWxmLmJsb2NrX3Zpc3VhbCA9IEZhbHNlCiAgICAgICAgICAgICAgICByZXR1cm4gVHJ1ZQogICAgICAgICAgICByZXR1cm4gRmFsc2UKCiAgICBkZWYgcmVjb3ZlcihzZWxmKToKICAgICAgICAiIiLnoa7orqTlupXnm5jlt7LlgZzovabmiJZNQ1Xlt7LmgaLlpI3mraPluLjlkI7op6PpmaTml6for7fmsYLkuI7pmLvloZ7jgIIiIiIKICAgICAgICB3aXRoIHNlbGYubG9jazoKICAgICAgICAgICAgc2VsZi5wZW5kaW5nID0gc2VsZi53YWl0aW5nX3JlcXVlc3QgPSBzZWxmLmxhc3RfdGVybWluYWwgPSBOb25lCiAgICAgICAgICAgIHNlbGYuZXZlbnRzLmNsZWFyKCkKICAgICAgICAgICAgc2VsZi5ibG9ja192aXN1YWwgPSBzZWxmLnJlY292ZXJ5X3JlcXVpcmVkID0gRmFsc2UKICAgICAgICAgICAgc2VsZi5zZXNzaW9uICs9IDEKCgpjbGFzcyBSaW5nU2hpZnRQcm90b2NvbE1peGluOgogICAgZGVmIGluaXRfcmluZ19zaGlmdChzZWxmKToKICAgICAgICBzZWxmLnJpbmdfc2hpZnRfY2hhbm5lbCA9IFJpbmdTaGlmdENoYW5uZWwoKQoKICAgIGRlZiBhbGxvY2F0ZV9yaW5nX3NoaWZ0X2lkKHNlbGYpOgogICAgICAgIHJldHVybiBzZWxmLnJpbmdfc2hpZnRfY2hhbm5lbC5hbGxvY2F0ZSgpCgogICAgZGVmIHBvcF9yaW5nX3NoaWZ0X3N0YXR1c2VzKHNlbGYpOgogICAgICAgIHJldHVybiBzZWxmLnJpbmdfc2hpZnRfY2hhbm5lbC5wb3AoKQoKICAgIGRlZiByZWxlYXNlX3Jpbmdfc2hpZnQoc2VsZiwgcmVxdWVzdF9pZCk6CiAgICAgICAgcmV0dXJuIHNlbGYucmluZ19zaGlmdF9jaGFubmVsLnJlbGVhc2UocmVxdWVzdF9pZCkKCiAgICBkZWYgcGF1c2VfcmluZ19zaGlmdF92aXN1YWwoc2VsZik6CiAgICAgICAgc2VsZi5yaW5nX3NoaWZ0X2NoYW5uZWwuYmxvY2tfdmlzdWFsID0gVHJ1ZQoKICAgIGRlZiBhYm9ydF9yaW5nX3NoaWZ0KHNlbGYpOgogICAgICAgIHNlbGYucmluZ19zaGlmdF9jaGFubmVsLnJlY292ZXIoKQogICAgICAgIHJldHVybiBUcnVlCgogICAgZGVmIG1jdV9zdGF0dXNfc25hcHNob3Qoc2VsZiwgbm93PU5vbmUpOgogICAgICAgIG1vbml0b3IgPSBnZXRhdHRyKHNlbGYsICdtY3Vfc3RhdHVzX21vbml0b3InLCBOb25lKQogICAgICAgIGlmIG1vbml0b3IgaXMgbm90IE5vbmU6CiAgICAgICAgICAgIHJldHVybiBtb25pdG9yLnNuYXBzaG90KAogICAgICAgICAgICAgICAgY29ubmVjdGVkPWJvb2woZ2V0YXR0cihzZWxmLCAnaXNfY29ubmVjdGVkJywgRmFsc2UpKSwKICAgICAgICAgICAgICAgIGxpbmtfc2Vzc2lvbj1zZWxmLnJpbmdfc2hpZnRfc2Vzc2lvbiwKICAgICAgICAgICAgICAgIG5vdz1ub3csCiAgICAgICAgICAgICkKICAgICAgICByZXR1cm4gZGljdChjb25uZWN0ZWQ9Ym9vbChnZXRhdHRyKHNlbGYsICdpc19jb25uZWN0ZWQnLCBGYWxzZSkpLCBvbmxpbmU9RmFsc2UsCiAgICAgICAgICAgICAgICAgICAgc3RhdGU9Tm9uZSwgc3RhdGVfbmFtZT0nVU5LTk9XTicsIGJvb3RfaWQ9Tm9uZSwgc2VxdWVuY2U9Tm9uZSwKICAgICAgICAgICAgICAgICAgICBhZ2Vfc2VjPU5vbmUsIHJlYWR5PUZhbHNlKQoKICAgIEBwcm9wZXJ0eQogICAgZGVmIHJpbmdfc2hpZnRfc2Vzc2lvbihzZWxmKToKICAgICAgICByZXR1cm4gc2VsZi5yaW5nX3NoaWZ0X2NoYW5uZWwuc2Vzc2lvbgoKCmNsYXNzIFJpbmdTaGlmdEJyaWRnZU1peGluKFJpbmdTaGlmdFByb3RvY29sTWl4aW4pOgogICAgZGVmIHJpbmdfc2hpZnQoc2VsZiwgZHhfbW0sIGR5X21tLCB0aW1lX2RzLCByZXF1ZXN0X2lkKToKICAgICAgICBwYWNrZXQgPSBlbmNvZGVfcmluZ19zaGlmdChkeF9tbSwgZHlfbW0sIHRpbWVfZHMsIHJlcXVlc3RfaWQpCiAgICAgICAgc2VsZi5yaW5nX3NoaWZ0X2NoYW5uZWwuYmVnaW4ocGFja2V0KQogICAgICAgIGR4LCBkeSwgZHVyYXRpb24sIHNlcXVlbmNlID0gc3RydWN0LnVucGFjaygnPGhoQkInLCBwYWNrZXRbMjo4XSkKICAgICAgICByZXR1cm4gc2VsZi5fc2VuZChmJ1JJTkdfU0hJRlQge2R4fSB7ZHl9IHtkdXJhdGlvbn0ge3NlcXVlbmNlfScpCgogICAgZGVmIHJlbGVhc2VfcmluZ19zaGlmdChzZWxmLCByZXF1ZXN0X2lkKToKICAgICAgICBjaGFubmVsID0gc2VsZi5yaW5nX3NoaWZ0X2NoYW5uZWwKICAgICAgICB0ZXJtaW5hbCA9IGNoYW5uZWwubGFzdF90ZXJtaW5hbAogICAgICAgIGlmIHRlcm1pbmFsIGlzIE5vbmUgb3IgdGVybWluYWxbMV0ucmVxdWVzdF9pZCAhPSByZXF1ZXN0X2lkIG9yIHRlcm1pbmFsWzFdLnN0YXRlICE9IERPTkU6CiAgICAgICAgICAgIHJldHVybiBGYWxzZQogICAgICAgIGlmIG5vdCBzZWxmLl9zZW5kKGYnUklOR19TSElGVF9SRVNVTUUge3JlcXVlc3RfaWR9Jyk6CiAgICAgICAgICAgIHJldHVybiBGYWxzZQogICAgICAgIHJldHVybiBjaGFubmVsLnJlbGVhc2UocmVxdWVzdF9pZCkKCiAgICBkZWYgcmluZ19zaGlmdF9zdGF0dXNfY2FsbGJhY2soc2VsZiwgbXNnKToKICAgICAgICB0cnk6CiAgICAgICAgICAgIGRhdGEgPSBqc29uLmxvYWRzKG1zZy5kYXRhKQogICAgICAgICAgICBzdGF0dXMgPSBSaW5nU2hpZnRTdGF0dXMoKip7a2V5OiBkYXRhW2tleV0gZm9yIGtleSBpbiAoJ3JlcXVlc3RfaWQnLCAnc3RhdGUnLCAncmVhc29uJywgJ3pvbmUnKX0pCiAgICAgICAgICAgIHN0YW1wID0gaW50KGRhdGEuZ2V0KCdzdGFtcF9ucycsIDApKQogICAgICAgIGV4Y2VwdCAoVmFsdWVFcnJvciwgS2V5RXJyb3IsIFR5cGVFcnJvcik6CiAgICAgICAgICAgIHJldHVybiBGYWxzZQogICAgICAgIHJldHVybiBzZWxmLnJpbmdfc2hpZnRfY2hhbm5lbC5wdXNoKHN0YXR1cywgc3RhbXBfbnM9c3RhbXApCgogICAgZGVmIHJlY292ZXJfcmluZ19zaGlmdChzZWxmKToKICAgICAgICBpZiBzZWxmLl9zZW5kKCdSSU5HX1NISUZUX1JFQ09WRVInKToKICAgICAgICAgICAgc2VsZi5yaW5nX3NoaWZ0X2NoYW5uZWwucmVjb3ZlcigpCiAgICAgICAgICAgIHJldHVybiBUcnVlCiAgICAgICAgcmV0dXJuIEZhbHNlCgogICAgZGVmIGFib3J0X3Jpbmdfc2hpZnQoc2VsZik6CiAgICAgICAgc2VsZi5fc2VuZCgnUklOR19TSElGVF9SRUNPVkVSJykKICAgICAgICBzZWxmLnJpbmdfc2hpZnRfY2hhbm5lbC5yZWNvdmVyKCkKICAgICAgICByZXR1cm4gVHJ1ZQoKICAgIGRlZiBtY3Vfc3RhdHVzX3NuYXBzaG90KHNlbGYsIG5vdz1Ob25lKToKICAgICAgICBtb25pdG9yID0gZ2V0YXR0cihnZXRhdHRyKHNlbGYsICdub2RlJywgTm9uZSksICdtY3Vfc3RhdHVzX21vbml0b3InLCBOb25lKQogICAgICAgIGlmIG1vbml0b3IgaXMgbm90IE5vbmU6CiAgICAgICAgICAgIHJldHVybiBtb25pdG9yLnNuYXBzaG90KGNvbm5lY3RlZD1ib29sKHNlbGYuaXNfY29ubmVjdGVkKSwgbm93PW5vdykKICAgICAgICByZXR1cm4gc3VwZXIoKS5tY3Vfc3RhdHVzX3NuYXBzaG90KG5vdz1ub3cpCg=='
CTRL_B64 = 'IiIi546v6Ze057KX56e7djHvvJrln7rkuo7lt7LlrozmiJDlt6XkvY3jgIHnjrDlnLrmoIflrprlj4rlkIxyZXF1ZXN0X2lk55qE57uI5oCB5Y+N6aaI44CCIiIiCgppbXBvcnQgbWF0aAppbXBvcnQgdGltZQoKZnJvbSBhZ3ZfdmlzaW9uLm1jdV9oZWFydGJlYXQgaW1wb3J0IElOSVQsIFJFQURZLCBCVVNZLCBGQVVMVApmcm9tIGFndl92aXNpb24ucmluZ19zaGlmdF9wcm90b2NvbCBpbXBvcnQgV0FJVF9UQUlMLCBSVU5OSU5HLCBET05FLCBSRUpFQ1RFRCwgRkFJTEVELCBDQU5DRUxMRUQsIFNUQVRFX05BTUVTCmZyb20gYWd2X3Zpc2lvbi5ydW50aW1lX2NvbmZpZyBpbXBvcnQgZ2V0X3NlY3Rpb24KCgpTSElGVF9ERUZBVUxUUyA9IGdldF9zZWN0aW9uKCdyaW5nX3NoaWZ0JykKU0VBUkNIX0FSR1VNRU5UUyA9IHR1cGxlKFNISUZUX0RFRkFVTFRTKQoKCmRlZiBhZGRfYXJndW1lbnRzKHBhcnNlcik6CiAgICBkID0gU0hJRlRfREVGQVVMVFMKICAgIHBhcnNlci5hZGRfYXJndW1lbnQoJy0tcHJvY2Vzcy0zLXRvLTEtZHktbW0nLCB0eXBlPWZsb2F0LCBkZWZhdWx0PWZsb2F0KGRbJ3Byb2Nlc3NfM190b18xX2R5X21tJ10pLCBoZWxwPSflrp7mtYvnspfliqDlt6Uz4oaSMeeahOWcuuWcsFnkvY3np7vvvJswPeacqumFjee9ricpCiAgICBwYXJzZXIuYWRkX2FyZ3VtZW50KCctLXN0b3JhZ2UtMy10by0xLWR4LW1tJywgdHlwZT1mbG9hdCwgZGVmYXVsdD1mbG9hdChkWydzdG9yYWdlXzNfdG9fMV9keF9tbSddKSwgaGVscD0n5a6e5rWL5pqC5a2YM+KGkjHnmoTlnLrlnLBY5L2N56e777ybMD3mnKrphY3nva4nKQogICAgcGFyc2VyLmFkZF9hcmd1bWVudCgnLS1zaGlmdC1yYXRpbycsIHR5cGU9ZmxvYXQsIGRlZmF1bHQ9ZmxvYXQoZFsnc2hpZnRfcmF0aW8nXSkpCiAgICBwYXJzZXIuYWRkX2FyZ3VtZW50KCctLXNoaWZ0LXRpbWUtZHMnLCB0eXBlPWludCwgZGVmYXVsdD1pbnQoZFsnc2hpZnRfdGltZV9kcyddKSwgaGVscD0nM+KGlDHnspfnp7vmnJ/mnJvml7bplb/vvIwwPeaMiXNoaWZ0X3NwZWVkX21tX3PmiJblm7rku7bpu5jorqTpgJ/luqYnKQogICAgcGFyc2VyLmFkZF9hcmd1bWVudCgnLS1zaGlmdC1zcGVlZC1tbS1zJywgdHlwZT1mbG9hdCwgZGVmYXVsdD1mbG9hdChkWydzaGlmdF9zcGVlZF9tbV9zJ10pLCBoZWxwPScweDIz57KX56e75pyf5pyb6YCf5bqmKG1tL3Mp77yMdGltZV9kcz0w5pe25o2i566X5Li6dGltZV9kcycpCiAgICBwYXJzZXIuYWRkX2FyZ3VtZW50KCctLXNoaWZ0LWVxdWFsLXNwYWNpbmctY29uZmlybWVkJywgYWN0aW9uPSdzdG9yZV90cnVlJywgZGVmYXVsdD1ib29sKGRbJ3NoaWZ0X2VxdWFsX3NwYWNpbmdfY29uZmlybWVkJ10pLCBoZWxwPSflt7Llrp7mtYvnoa7orqTnrYnot53vvIzlhYHorrjnm7jpgrvlt6XkvY3mjInljYrot53nspfnp7snKQogICAgcGFyc2VyLmFkZF9hcmd1bWVudCgnLS1zaGlmdC1taXNzaW5nLWZyYW1lcycsIHR5cGU9aW50LCBkZWZhdWx0PWludChkWydzaGlmdF9taXNzaW5nX2ZyYW1lcyddKSwKICAgICAgICAgICAgICAgICAgICAgICAgaGVscD0n55uu5qCH546v6L+e57ut57y65aSx5bin5pWw6L6+5Yiw6K+l5YC85omN5YWB6K645Y+RMHgyM++8iOa2iOaKlu+8iScpCiAgICBwYXJzZXIuYWRkX2FyZ3VtZW50KCctLXNoaWZ0LW1pc3Npbmctc2VjJywgdHlwZT1mbG9hdCwgZGVmYXVsdD1mbG9hdChkWydzaGlmdF9taXNzaW5nX3NlYyddKSwKICAgICAgICAgICAgICAgICAgICAgICAgaGVscD0n55uu5qCH546v6L+e57ut57y65aSx5pe26ZW/6L6+5Yiw6K+l56eS5pWw5omN5YWB6K645Y+RMHgyM++8iOe8k+WGsu+8iScpCiAgICByZXR1cm4gcGFyc2VyCgoKY2xhc3MgUmluZ1NoaWZ0Q29udHJvbGxlcjoKICAgIGRlZiBfX2luaXRfXyhzZWxmLCB6b25lPTMsIGZ1bGxfZGlzcGxhY2VtZW50X21tPTAuLCByYXRpbz0uNywgdGltZV9kcz0wLCBlcXVhbF9zcGFjaW5nPUZhbHNlLAogICAgICAgICAgICAgICAgIG1pc3NpbmdfZnJhbWVzPTAsIG1pc3Npbmdfc2VjPTAuLCBzcGVlZF9tbV9zPTAuKToKICAgICAgICBpZiAoem9uZSBub3QgaW4gKDMsIDQpIG9yIG5vdCBtYXRoLmlzZmluaXRlKGZ1bGxfZGlzcGxhY2VtZW50X21tKQogICAgICAgICAgICAgICAgb3Igbm90IG1hdGguaXNmaW5pdGUocmF0aW8pIG9yIG5vdCAwIDwgcmF0aW8gPD0gMQogICAgICAgICAgICAgICAgb3IgdHlwZSh0aW1lX2RzKSBpcyBub3QgaW50IG9yIG5vdCAwIDw9IHRpbWVfZHMgPD0gMjU1CiAgICAgICAgICAgICAgICBvciBpbnQobWlzc2luZ19mcmFtZXMpIDwgMCBvciBub3QgbWF0aC5pc2Zpbml0ZShtaXNzaW5nX3NlYykgb3IgbWlzc2luZ19zZWMgPCAwCiAgICAgICAgICAgICAgICBvciBub3QgbWF0aC5pc2Zpbml0ZShzcGVlZF9tbV9zKSBvciBzcGVlZF9tbV9zIDwgMCk6CiAgICAgICAgICAgIHJhaXNlIFZhbHVlRXJyb3IoJ2ludmFsaWQgcmluZyBzaGlmdCBjYWxpYnJhdGlvbi9yYXRpby90aW1lL3pvbmUvZGVib3VuY2UnKQogICAgICAgIHNlbGYuem9uZSwgc2VsZi5mdWxsX2Rpc3BsYWNlbWVudF9tbSA9IHpvbmUsIGZsb2F0KGZ1bGxfZGlzcGxhY2VtZW50X21tKQogICAgICAgIHNlbGYucmF0aW8sIHNlbGYudGltZV9kcywgc2VsZi5lcXVhbF9zcGFjaW5nID0gZmxvYXQocmF0aW8pLCB0aW1lX2RzLCBib29sKGVxdWFsX3NwYWNpbmcpCiAgICAgICAgc2VsZi5zcGVlZF9tbV9zID0gZmxvYXQoc3BlZWRfbW1fcykKICAgICAgICAjIOa2iOaKli/nvJPlhrLvvJrnm67moIfpnIDov57nu63nvLrlpLFO5bin5LiU5oyB57utVOenkuaJjeWPkTB4MjPvvIznu5nmjaLnm67moIflkI7nmoTnjq/lj7fph43mlrDnoa7orqTnlZnml7bpl7TjgIIKICAgICAgICBzZWxmLm1pc3NpbmdfZnJhbWVzLCBzZWxmLm1pc3Npbmdfc2VjID0gaW50KG1pc3NpbmdfZnJhbWVzKSwgZmxvYXQobWlzc2luZ19zZWMpCiAgICAgICAgc2VsZi5fbWlzc2luZ19rZXkgPSBOb25lCiAgICAgICAgc2VsZi5fbWlzc2luZ19jb3VudCA9IDAKICAgICAgICBzZWxmLl9taXNzaW5nX3NpbmNlID0gTm9uZQogICAgICAgIHNlbGYucmVmZXJlbmNlX3JpbmcgPSBOb25lCiAgICAgICAgc2VsZi5wZW5kaW5nID0gTm9uZQogICAgICAgIHNlbGYuY29tcGxldGVkID0gRmFsc2UKICAgICAgICBzZWxmLnJlc3VtZWQgPSBGYWxzZQogICAgICAgIHNlbGYuc3RhdGUsIHNlbGYucmVhc29uID0gJ0lETEUnLCAnJwogICAgICAgIHNlbGYuX3JlcXVlc3RfaWQgPSBOb25lCiAgICAgICAgc2VsZi5fc2Vzc2lvbiA9IE5vbmUKICAgICAgICBzZWxmLl9hdHRlbXB0ZWQgPSBOb25lCiAgICAgICAgc2VsZi5fYXV0b19yZXRyeV9rZXkgPSBOb25lCiAgICAgICAgc2VsZi5fZmFpbGVkX3BlbmRpbmcgPSBOb25lCiAgICAgICAgc2VsZi5fZmFpbGVkX2tleSA9IE5vbmUKICAgICAgICBzZWxmLl9mYWlsZWRfc3RhdHVzID0gTm9uZQogICAgICAgIHNlbGYuX3dhaXRfYm9vdF9pZCA9IE5vbmUKICAgICAgICBzZWxmLl93YWl0X3NlcSA9IE5vbmUKICAgICAgICBzZWxmLl9zYXdfZmF1bHQgPSBGYWxzZQogICAgICAgIHNlbGYuX25vcm1hbF9jb3VudCA9IDAKCiAgICBAY2xhc3NtZXRob2QKICAgIGRlZiBmcm9tX2FyZ3MoY2xzLCBhcmdzLCB6b25lPTMpOgogICAgICAgIGQgPSBTSElGVF9ERUZBVUxUUwogICAgICAgIGtleSA9ICdwcm9jZXNzXzNfdG9fMV9keV9tbScgaWYgem9uZSA9PSAzIGVsc2UgJ3N0b3JhZ2VfM190b18xX2R4X21tJwogICAgICAgIHJldHVybiBjbHMoem9uZSwgZ2V0YXR0cihhcmdzLCBrZXksIGZsb2F0KGRba2V5XSkpLAogICAgICAgICAgICAgICAgICAgZ2V0YXR0cihhcmdzLCAnc2hpZnRfcmF0aW8nLCBmbG9hdChkWydzaGlmdF9yYXRpbyddKSksCiAgICAgICAgICAgICAgICAgICBnZXRhdHRyKGFyZ3MsICdzaGlmdF90aW1lX2RzJywgaW50KGRbJ3NoaWZ0X3RpbWVfZHMnXSkpLAogICAgICAgICAgICAgICAgICAgZ2V0YXR0cihhcmdzLCAnc2hpZnRfZXF1YWxfc3BhY2luZ19jb25maXJtZWQnLCBib29sKGRbJ3NoaWZ0X2VxdWFsX3NwYWNpbmdfY29uZmlybWVkJ10pKSwKICAgICAgICAgICAgICAgICAgIGdldGF0dHIoYXJncywgJ3NoaWZ0X21pc3NpbmdfZnJhbWVzJywgaW50KGRbJ3NoaWZ0X21pc3NpbmdfZnJhbWVzJ10pKSwKICAgICAgICAgICAgICAgICAgIGdldGF0dHIoYXJncywgJ3NoaWZ0X21pc3Npbmdfc2VjJywgZmxvYXQoZFsnc2hpZnRfbWlzc2luZ19zZWMnXSkpLAogICAgICAgICAgICAgICAgICAgZ2V0YXR0cihhcmdzLCAnc2hpZnRfc3BlZWRfbW1fcycsIGZsb2F0KGRbJ3NoaWZ0X3NwZWVkX21tX3MnXSkpKQoKICAgIGRlZiBfcmVzZXRfbWlzc2luZyhzZWxmKToKICAgICAgICBzZWxmLl9taXNzaW5nX2tleSA9IE5vbmUKICAgICAgICBzZWxmLl9taXNzaW5nX2NvdW50ID0gMAogICAgICAgIHNlbGYuX21pc3Npbmdfc2luY2UgPSBOb25lCgogICAgZGVmIF9jbGVhcl9mYWlsZWRfd2FpdChzZWxmKToKICAgICAgICBzZWxmLl9mYWlsZWRfcGVuZGluZyA9IE5vbmUKICAgICAgICBzZWxmLl9mYWlsZWRfa2V5ID0gTm9uZQogICAgICAgIHNlbGYuX2ZhaWxlZF9zdGF0dXMgPSBOb25lCiAgICAgICAgc2VsZi5fd2FpdF9ib290X2lkID0gTm9uZQogICAgICAgIHNlbGYuX3dhaXRfc2VxID0gTm9uZQogICAgICAgIHNlbGYuX3Nhd19mYXVsdCA9IEZhbHNlCiAgICAgICAgc2VsZi5fbm9ybWFsX2NvdW50ID0gMAoKICAgIGRlZiByZWNvcmRfY29tcGxldGlvbihzZWxmLCByaW5nKToKICAgICAgICBpZiBzZWxmLnBlbmRpbmcgaXMgTm9uZSBhbmQgc2VsZi5zdGF0ZSBub3QgaW4gKCdGQUlMRUQnLCAnQ0FOQ0VMTEVEJywgJ0VSUk9SJywgJ1JFQ09WRVJZJykgYW5kIHJpbmcgaW4gKDEsIDIsIDMpOgogICAgICAgICAgICBzZWxmLnJlZmVyZW5jZV9yaW5nID0gcmluZwogICAgICAgICAgICBzZWxmLl9hdHRlbXB0ZWQgPSBOb25lCiAgICAgICAgICAgIHNlbGYuX2F1dG9fcmV0cnlfa2V5ID0gTm9uZQogICAgICAgICAgICBzZWxmLl9yZXNldF9taXNzaW5nKCkKICAgICAgICAgICAgaWYgc2VsZi5zdGF0ZSA9PSAnUkVKRUNURUQnOgogICAgICAgICAgICAgICAgc2VsZi5zdGF0ZSwgc2VsZi5yZWFzb24gPSAnSURMRScsICdjdXJyZW50IGFjdGlvbiBjb21wbGV0ZWQ7IHdhaXRpbmcgbmV4dCB0YXJnZXQnCgogICAgZGVmIHJlc2V0KHNlbGYpOgogICAgICAgIGlmIHNlbGYucGVuZGluZyBpcyBub3QgTm9uZSBvciBzZWxmLl9yZXF1ZXN0X2lkIGlzIG5vdCBOb25lOgogICAgICAgICAgICBzZWxmLnN0YXRlLCBzZWxmLnJlYXNvbiA9ICdSRUNPVkVSWScsICdyaW5nIHNoaWZ0IHJlc2V0OiBjb25maXJtIHN0b3BwZWQvY2FuY2VsbGVkIGJlZm9yZSBtYW51YWwgcmVjb3ZlcnknCiAgICAgICAgICAgIHJldHVybgogICAgICAgIHNlbGYucmVmZXJlbmNlX3JpbmcgPSBOb25lCiAgICAgICAgc2VsZi5zdGF0ZSwgc2VsZi5yZWFzb24gPSAnSURMRScsICcnCiAgICAgICAgc2VsZi5fYXR0ZW1wdGVkID0gTm9uZQogICAgICAgIHNlbGYuX2F1dG9fcmV0cnlfa2V5ID0gTm9uZQogICAgICAgIHNlbGYuX2NsZWFyX2ZhaWxlZF93YWl0KCkKICAgICAgICBzZWxmLl9yZXNldF9taXNzaW5nKCkKCiAgICBkZWYgX2Vycm9yKHNlbGYsIHJlYXNvbiwgcmVjb3Zlcnk9RmFsc2UpOgogICAgICAgIHNlbGYucGVuZGluZyA9IE5vbmUKICAgICAgICBzZWxmLnN0YXRlID0gJ1JFQ09WRVJZJyBpZiByZWNvdmVyeSBlbHNlICdFUlJPUicKICAgICAgICBzZWxmLnJlYXNvbiA9IHJlYXNvbgogICAgICAgIHJldHVybiBUcnVlCgogICAgZGVmIF9yZWxlYXNlX3JlamVjdGVkKHNlbGYsIHByb3RvY29sLCBzdGF0dXMsIHZpc2libGVfbW0sIHRhcmdldCk6CiAgICAgICAgYWJvcnQgPSBnZXRhdHRyKHByb3RvY29sLCAnYWJvcnRfcmluZ19zaGlmdCcsIE5vbmUpCiAgICAgICAgaWYgY2FsbGFibGUoYWJvcnQpOgogICAgICAgICAgICBhYm9ydCgpCiAgICAgICAgZWxzZToKICAgICAgICAgICAgcHJvdG9jb2wucmluZ19zaGlmdF9jaGFubmVsLnJlY292ZXIoKQogICAgICAgIHNlbGYucGVuZGluZyA9IE5vbmUKICAgICAgICBzZWxmLl9yZXF1ZXN0X2lkID0gc2VsZi5fc2Vzc2lvbiA9IE5vbmUKICAgICAgICBzZWxmLl9jbGVhcl9mYWlsZWRfd2FpdCgpCiAgICAgICAgc2VsZi5fcmVzZXRfbWlzc2luZygpCiAgICAgICAgc2VsZi5zdGF0ZSA9ICdSRUpFQ1RFRCcKICAgICAgICBzZWxmLnJlYXNvbiA9IGYnUklOR19TSElGVCByZXF1ZXN0PXtzdGF0dXMucmVxdWVzdF9pZH0gUkVKRUNURUQgcmVhc29uPXtzdGF0dXMucmVhc29ufTsgcmVzdW1lIHZpc3VhbCcKICAgICAgICByZXR1cm4gdGFyZ2V0IG5vdCBpbiB2aXNpYmxlX21tCgogICAgZGVmIF9lbnRlcl9mYWlsZWRfd2FpdChzZWxmLCBzdGF0dXMsIHByb3RvY29sLCBub3cpOgogICAgICAgIHBhdXNlID0gZ2V0YXR0cihwcm90b2NvbCwgJ3BhdXNlX3Jpbmdfc2hpZnRfdmlzdWFsJywgTm9uZSkKICAgICAgICBpZiBjYWxsYWJsZShwYXVzZSk6CiAgICAgICAgICAgIHBhdXNlKCkKICAgICAgICBlbHNlOgogICAgICAgICAgICBwcm90b2NvbC5yaW5nX3NoaWZ0X2NoYW5uZWwuYmxvY2tfdmlzdWFsID0gVHJ1ZQogICAgICAgIGlmIHNlbGYucGVuZGluZyBpcyBub3QgTm9uZToKICAgICAgICAgICAgc2VsZi5fZmFpbGVkX3BlbmRpbmcgPSBkaWN0KHNlbGYucGVuZGluZykKICAgICAgICBzZWxmLl9mYWlsZWRfa2V5ID0gc2VsZi5fYXR0ZW1wdGVkCiAgICAgICAgc2VsZi5fZmFpbGVkX3N0YXR1cyA9IHN0YXR1cwogICAgICAgIHNlbGYucGVuZGluZyA9IE5vbmUKICAgICAgICBzZWxmLl9yZXF1ZXN0X2lkID0gc3RhdHVzLnJlcXVlc3RfaWQKICAgICAgICBpZiBzZWxmLl9zZXNzaW9uIGlzIE5vbmU6CiAgICAgICAgICAgIHNlbGYuX3Nlc3Npb24gPSBwcm90b2NvbC5yaW5nX3NoaWZ0X3Nlc3Npb24KICAgICAgICBzZWxmLl9yZXNldF9taXNzaW5nKCkKICAgICAgICBzbmFwX2ZuID0gZ2V0YXR0cihwcm90b2NvbCwgJ21jdV9zdGF0dXNfc25hcHNob3QnLCBOb25lKQogICAgICAgIHNuYXAgPSBzbmFwX2ZuKG5vdz1ub3cpIGlmIGNhbGxhYmxlKHNuYXBfZm4pIGVsc2UgTm9uZQogICAgICAgIHNlbGYuX3dhaXRfYm9vdF9pZCA9IE5vbmUgaWYgbm90IHNuYXAgZWxzZSBzbmFwLmdldCgnYm9vdF9pZCcpCiAgICAgICAgc2VsZi5fd2FpdF9zZXEgPSBOb25lIGlmIG5vdCBzbmFwIGVsc2Ugc25hcC5nZXQoJ3NlcXVlbmNlJykKICAgICAgICBzZWxmLl9zYXdfZmF1bHQgPSBib29sKHNuYXAgYW5kIHNuYXAuZ2V0KCdvbmxpbmUnKSBhbmQgc25hcC5nZXQoJ3N0YXRlJykgaW4gKElOSVQsIEZBVUxUKSkKICAgICAgICBzZWxmLl9ub3JtYWxfY291bnQgPSAwCiAgICAgICAgc2VsZi5zdGF0ZSA9ICdGQUlMRUQnCiAgICAgICAgc2VsZi5yZWFzb24gPSAoZidSSU5HX1NISUZUIHJlcXVlc3Q9e3N0YXR1cy5yZXF1ZXN0X2lkfSBGQUlMRUQgcmVhc29uPXtzdGF0dXMucmVhc29ufTsgJwogICAgICAgICAgICAgICAgICAgICAgIGYnd2FpdGluZyBub3JtYWwgc2lnbmFsIHRvIHJlc3VtZScpCiAgICAgICAgcmV0dXJuIFRydWUKCiAgICBkZWYgX3Jlc3VtZV9mcm9tX2ZhaWxlZChzZWxmLCBwcm90b2NvbCwgZGV0YWlsPSdNQ1Ugbm9ybWFsJyk6CiAgICAgICAgYWJvcnQgPSBnZXRhdHRyKHByb3RvY29sLCAnYWJvcnRfcmluZ19zaGlmdCcsIE5vbmUpCiAgICAgICAgaWYgY2FsbGFibGUoYWJvcnQpOgogICAgICAgICAgICBhYm9ydCgpCiAgICAgICAgZWxzZToKICAgICAgICAgICAgcHJvdG9jb2wucmluZ19zaGlmdF9jaGFubmVsLnJlY292ZXIoKQogICAgICAgIGlmIG5vdCBzZWxmLl9zYXdfZmF1bHQgYW5kIHNlbGYuX2ZhaWxlZF9rZXkgaXMgbm90IE5vbmU6CiAgICAgICAgICAgIHNlbGYuX2F1dG9fcmV0cnlfa2V5ID0gc2VsZi5fZmFpbGVkX2tleQogICAgICAgIGVsc2U6CiAgICAgICAgICAgIHNlbGYuX2F1dG9fcmV0cnlfa2V5ID0gTm9uZQogICAgICAgIHNlbGYucGVuZGluZyA9IE5vbmUKICAgICAgICBzZWxmLl9yZXF1ZXN0X2lkID0gc2VsZi5fc2Vzc2lvbiA9IE5vbmUKICAgICAgICBzZWxmLl9hdHRlbXB0ZWQgPSBOb25lCiAgICAgICAgc2VsZi5fY2xlYXJfZmFpbGVkX3dhaXQoKQogICAgICAgIHNlbGYuX3Jlc2V0X21pc3NpbmcoKQogICAgICAgIHNlbGYucmVzdW1lZCA9IFRydWUKICAgICAgICBzZWxmLnN0YXRlID0gJ0lETEUnCiAgICAgICAgc2VsZi5yZWFzb24gPSBmJ1JJTkdfU0hJRlQgcmVjb3ZlcmVkICh7ZGV0YWlsfSk7IHJlc3VtZSB0YXNrJwoKICAgIGRlZiBtYW51YWxfcmVjb3Zlcnkoc2VsZiwgcHJvdG9jb2wpOgogICAgICAgIHdhc19mYWlsZWQgPSBzZWxmLnN0YXRlID09ICdGQUlMRUQnCiAgICAgICAgcmVjb3ZlciA9IGdldGF0dHIocHJvdG9jb2wsICdyZWNvdmVyX3Jpbmdfc2hpZnQnLCBOb25lKQogICAgICAgIGlmIHJlY292ZXIgaXMgbm90IE5vbmU6CiAgICAgICAgICAgIGlmIG5vdCByZWNvdmVyKCk6CiAgICAgICAgICAgICAgICByZXR1cm4gRmFsc2UKICAgICAgICBlbHNlOgogICAgICAgICAgICBwcm90b2NvbC5yaW5nX3NoaWZ0X2NoYW5uZWwucmVjb3ZlcigpCiAgICAgICAgc2VsZi5wZW5kaW5nID0gTm9uZQogICAgICAgIHNlbGYuX3JlcXVlc3RfaWQgPSBzZWxmLl9zZXNzaW9uID0gTm9uZQogICAgICAgIGlmIG5vdCB3YXNfZmFpbGVkOgogICAgICAgICAgICBzZWxmLnJlZmVyZW5jZV9yaW5nID0gTm9uZQogICAgICAgIHNlbGYuX2F0dGVtcHRlZCA9IE5vbmUKICAgICAgICBzZWxmLl9hdXRvX3JldHJ5X2tleSA9IE5vbmUKICAgICAgICBzZWxmLl9jbGVhcl9mYWlsZWRfd2FpdCgpCiAgICAgICAgc2VsZi5fcmVzZXRfbWlzc2luZygpCiAgICAgICAgc2VsZi5yZXN1bWVkID0gVHJ1ZQogICAgICAgIHNlbGYuc3RhdGUsIHNlbGYucmVhc29uID0gJ0lETEUnLCAnb3BlcmF0b3IgY29uZmlybWVkIHN0b3BwZWQvY2FuY2VsbGVkOyB3YWl0aW5nIG5ldyB2aXN1YWwgdGFyZ2V0JwogICAgICAgIHJldHVybiBUcnVlCgogICAgZGVmIHVwZGF0ZShzZWxmLCB0YXJnZXQsIHZpc2libGVfbW0sIHByb3RvY29sLCAqLCBhbGxvd19zZWFyY2g9VHJ1ZSwgbm93PU5vbmUsIGZyYW1lX3N0YW1wX25zPU5vbmUpOgogICAgICAgIG5vdyA9IHRpbWUubW9ub3RvbmljKCkgaWYgbm93IGlzIE5vbmUgZWxzZSBub3cKICAgICAgICBzZWxmLmNvbXBsZXRlZCA9IEZhbHNlCiAgICAgICAgc2VsZi5yZXN1bWVkID0gRmFsc2UKICAgICAgICBpZiBzZWxmLl9yZXF1ZXN0X2lkIGlzIG5vdCBOb25lIGFuZCAoCiAgICAgICAgICAgIG5vdCBwcm90b2NvbC5pc19jb25uZWN0ZWQKICAgICAgICAgICAgb3IgKHNlbGYuX3Nlc3Npb24gaXMgbm90IE5vbmUgYW5kIHByb3RvY29sLnJpbmdfc2hpZnRfc2Vzc2lvbiAhPSBzZWxmLl9zZXNzaW9uKQogICAgICAgICk6CiAgICAgICAgICAgIHNlbGYuX2NsZWFyX2ZhaWxlZF93YWl0KCkKICAgICAgICAgICAgcmV0dXJuIHNlbGYuX2Vycm9yKCdyaW5nIHNoaWZ0IGxpbmsgY2hhbmdlZDsgbWFudWFsIHJlY292ZXJ5IHJlcXVpcmVkOyBkbyBub3QgcmVwbGF5JywgVHJ1ZSkKICAgICAgICBwb3Bfc3RhdHVzZXMgPSBnZXRhdHRyKHByb3RvY29sLCAncG9wX3Jpbmdfc2hpZnRfc3RhdHVzZXMnLCBOb25lKQogICAgICAgIHN0YXR1c2VzID0gcG9wX3N0YXR1c2VzKCkgaWYgY2FsbGFibGUocG9wX3N0YXR1c2VzKSBlbHNlICgpCiAgICAgICAgaWYgc2VsZi5wZW5kaW5nIGlzIG5vdCBOb25lOgogICAgICAgICAgICBwZW5kaW5nID0gc2VsZi5wZW5kaW5nCiAgICAgICAgICAgIGZvciBzdGF0dXMgaW4gc3RhdHVzZXM6CiAgICAgICAgICAgICAgICBpZiBzdGF0dXMucmVxdWVzdF9pZCAhPSBzZWxmLl9yZXF1ZXN0X2lkIG9yIHN0YXR1cy56b25lICE9IHNlbGYuem9uZToKICAgICAgICAgICAgICAgICAgICBjb250aW51ZQogICAgICAgICAgICAgICAgaWYgc3RhdHVzLnN0YXRlIGluIChXQUlUX1RBSUwsIFJVTk5JTkcpOgogICAgICAgICAgICAgICAgICAgIHBlbmRpbmdbJ2FjayddID0gVHJ1ZQogICAgICAgICAgICAgICAgICAgIGlmIHNlbGYuc3RhdGUgIT0gJ1JVTk5JTkcnIG9yIHN0YXR1cy5zdGF0ZSA9PSBSVU5OSU5HOgogICAgICAgICAgICAgICAgICAgICAgICBzZWxmLnN0YXRlID0gU1RBVEVfTkFNRVNbc3RhdHVzLnN0YXRlXQogICAgICAgICAgICAgICAgICAgIHNlbGYucmVhc29uID0gZidSSU5HX1NISUZUIHJlcXVlc3Q9e3NlbGYuX3JlcXVlc3RfaWR9IHtzZWxmLnN0YXRlfTsgbm8gdmlzdWFsIGNvbW1hbmRzJwogICAgICAgICAgICAgICAgZWxpZiBzdGF0dXMuc3RhdGUgPT0gRE9ORToKICAgICAgICAgICAgICAgICAgICBzZWxmLnBlbmRpbmcgPSBOb25lCiAgICAgICAgICAgICAgICAgICAgc2VsZi5jb21wbGV0ZWQgPSBUcnVlCiAgICAgICAgICAgICAgICAgICAgc2VsZi5zdGF0ZSwgc2VsZi5yZWFzb24gPSAnUkVBQ1FVSVJFJywgJ1JJTkdfU0hJRlQgRE9ORTogZGlzY2FyZCBvbGQgZnJhbWVzIGFuZCByZWFjcXVpcmUgdGFyZ2V0JwogICAgICAgICAgICAgICAgICAgIHJldHVybiBUcnVlCiAgICAgICAgICAgICAgICBlbGlmIHN0YXR1cy5zdGF0ZSA9PSBSRUpFQ1RFRCBhbmQgc3RhdHVzLnJlYXNvbiAhPSA3OgogICAgICAgICAgICAgICAgICAgIHJldHVybiBzZWxmLl9yZWxlYXNlX3JlamVjdGVkKHByb3RvY29sLCBzdGF0dXMsIHZpc2libGVfbW0sIHRhcmdldCkKICAgICAgICAgICAgICAgIGVsaWYgc3RhdHVzLnN0YXRlID09IEZBSUxFRDoKICAgICAgICAgICAgICAgICAgICByZXR1cm4gc2VsZi5fZW50ZXJfZmFpbGVkX3dhaXQoc3RhdHVzLCBwcm90b2NvbCwgbm93KQogICAgICAgICAgICAgICAgZWxpZiBzdGF0dXMuc3RhdGUgaW4gKFJFSkVDVEVELCBDQU5DRUxMRUQpOgogICAgICAgICAgICAgICAgICAgIHJldHVybiBzZWxmLl9lcnJvcigKICAgICAgICAgICAgICAgICAgICAgICAgZidSSU5HX1NISUZUIHJlcXVlc3Q9e3NlbGYuX3JlcXVlc3RfaWR9IHtTVEFURV9OQU1FU1tzdGF0dXMuc3RhdGVdfSByZWFzb249e3N0YXR1cy5yZWFzb259JywKICAgICAgICAgICAgICAgICAgICAgICAgc3RhdHVzLnN0YXRlID09IENBTkNFTExFRCkKICAgICAgICAgICAgZHVlID0gcGVuZGluZ1snbGFzdF9zZW5kJ10gKyAuNQogICAgICAgICAgICBpZiBub3QgcGVuZGluZ1snYWNrJ10gYW5kIG5vdyA+PSBkdWU6CiAgICAgICAgICAgICAgICBpZiBwZW5kaW5nWydyZXRyaWVzJ10gPj0gMjoKICAgICAgICAgICAgICAgICAgICByZXR1cm4gc2VsZi5fZXJyb3IoJ1JJTkdfU0hJRlQgbm8gQUNLIGFmdGVyIHR3byBzYW1lLXJlcXVlc3QgcmV0cmllczsgbWFudWFsIHJlY292ZXJ5IHJlcXVpcmVkJykKICAgICAgICAgICAgICAgIHByb3RvY29sLnJpbmdfc2hpZnQoKnBlbmRpbmdbJ3BheWxvYWQnXSkKICAgICAgICAgICAgICAgIHBlbmRpbmdbJ3JldHJpZXMnXSArPSAxCiAgICAgICAgICAgICAgICBwZW5kaW5nWydsYXN0X3NlbmQnXSA9IG5vdwogICAgICAgICAgICBlbGlmIHBlbmRpbmdbJ2FjayddIGFuZCBub3cgPj0gcGVuZGluZ1snZGVhZGxpbmUnXSBhbmQgbm93ID49IGR1ZToKICAgICAgICAgICAgICAgIGlmIHBlbmRpbmdbJ3F1ZXJpZXMnXSA+PSAyOgogICAgICAgICAgICAgICAgICAgIHJldHVybiBzZWxmLl9lcnJvcignUklOR19TSElGVCB0ZXJtaW5hbCBzdGF0dXMgbWlzc2luZzsgc3RvcHBlZC9lcnJvciB3YWl0LCBuZXZlciBhc3N1bWUgRE9ORScpCiAgICAgICAgICAgICAgICBwcm90b2NvbC5yaW5nX3NoaWZ0KCpwZW5kaW5nWydwYXlsb2FkJ10pCiAgICAgICAgICAgICAgICBwZW5kaW5nWydxdWVyaWVzJ10gKz0gMQogICAgICAgICAgICAgICAgcGVuZGluZ1snbGFzdF9zZW5kJ10gPSBub3cKICAgICAgICAgICAgcmV0dXJuIFRydWUKICAgICAgICBpZiBzZWxmLnN0YXRlID09ICdGQUlMRUQnOgogICAgICAgICAgICBmb3Igc3RhdHVzIGluIHN0YXR1c2VzOgogICAgICAgICAgICAgICAgaWYgc3RhdHVzLnpvbmUgIT0gc2VsZi56b25lIG9yIChzZWxmLl9yZXF1ZXN0X2lkIGlzIG5vdCBOb25lIGFuZCBzdGF0dXMucmVxdWVzdF9pZCAhPSBzZWxmLl9yZXF1ZXN0X2lkKToKICAgICAgICAgICAgICAgICAgICBjb250aW51ZQogICAgICAgICAgICAgICAgaWYgc3RhdHVzLnN0YXRlIGluIChXQUlUX1RBSUwsIFJVTk5JTkcpOgogICAgICAgICAgICAgICAgICAgIHJlc3RvcmVkID0gZGljdChzZWxmLl9mYWlsZWRfcGVuZGluZykgaWYgc2VsZi5fZmFpbGVkX3BlbmRpbmcgaXMgbm90IE5vbmUgZWxzZSBkaWN0KAogICAgICAgICAgICAgICAgICAgICAgICBwYXlsb2FkPSgwLCAwLCAwLCBzdGF0dXMucmVxdWVzdF9pZCksIHJldHJpZXM9MCkKICAgICAgICAgICAgICAgICAgICBkeCwgZHksIGR1cmF0aW9uLCBfID0gcmVzdG9yZWRbJ3BheWxvYWQnXQogICAgICAgICAgICAgICAgICAgIGRpc3QgPSBhYnMoZHggb3IgZHkpCiAgICAgICAgICAgICAgICAgICAgc3BlZWQgPSBtaW4oMTAwLiwgZGlzdCAvIChkdXJhdGlvbiAqIC4xKSkgaWYgZHVyYXRpb24gYW5kIGRpc3QgZWxzZSA4MC4KICAgICAgICAgICAgICAgICAgICByZXN0b3JlZC51cGRhdGUoYWNrPVRydWUsIHF1ZXJpZXM9MCwgbGFzdF9zZW5kPW5vdywKICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgZGVhZGxpbmU9bm93ICsgNS4gKyBtYXgoMy4sIGRpc3QgLyBzcGVlZCArIDIuKSArIDEuKQogICAgICAgICAgICAgICAgICAgIHNlbGYucGVuZGluZyA9IHJlc3RvcmVkCiAgICAgICAgICAgICAgICAgICAgc2VsZi5fcmVxdWVzdF9pZCA9IHN0YXR1cy5yZXF1ZXN0X2lkCiAgICAgICAgICAgICAgICAgICAgc2VsZi5fY2xlYXJfZmFpbGVkX3dhaXQoKQogICAgICAgICAgICAgICAgICAgIHNlbGYuc3RhdGUgPSBTVEFURV9OQU1FU1tzdGF0dXMuc3RhdGVdCiAgICAgICAgICAgICAgICAgICAgc2VsZi5yZWFzb24gPSBmJ1JJTkdfU0hJRlQgcmVxdWVzdD17c2VsZi5fcmVxdWVzdF9pZH0ge3NlbGYuc3RhdGV9OyByZXN1bWVkIHdhaXRpbmcgdGVybWluYWwnCiAgICAgICAgICAgICAgICAgICAgcmV0dXJuIFRydWUKICAgICAgICAgICAgICAgIGVsaWYgc3RhdHVzLnN0YXRlID09IERPTkU6CiAgICAgICAgICAgICAgICAgICAgc2VsZi5fY2xlYXJfZmFpbGVkX3dhaXQoKQogICAgICAgICAgICAgICAgICAgIHNlbGYuY29tcGxldGVkID0gVHJ1ZQogICAgICAgICAgICAgICAgICAgIHNlbGYuc3RhdGUsIHNlbGYucmVhc29uID0gJ1JFQUNRVUlSRScsICdSSU5HX1NISUZUIERPTkU6IGRpc2NhcmQgb2xkIGZyYW1lcyBhbmQgcmVhY3F1aXJlIHRhcmdldCcKICAgICAgICAgICAgICAgICAgICByZXR1cm4gVHJ1ZQogICAgICAgICAgICAgICAgZWxpZiBzdGF0dXMuc3RhdGUgPT0gUkVKRUNURUQgYW5kIHN0YXR1cy5yZWFzb24gIT0gNzoKICAgICAgICAgICAgICAgICAgICByZXR1cm4gc2VsZi5fcmVsZWFzZV9yZWplY3RlZChwcm90b2NvbCwgc3RhdHVzLCB2aXNpYmxlX21tLCB0YXJnZXQpCiAgICAgICAgICAgICAgICBlbGlmIHN0YXR1cy5zdGF0ZSA9PSBDQU5DRUxMRUQ6CiAgICAgICAgICAgICAgICAgICAgc2VsZi5fY2xlYXJfZmFpbGVkX3dhaXQoKQogICAgICAgICAgICAgICAgICAgIHJldHVybiBzZWxmLl9lcnJvcihmJ1JJTkdfU0hJRlQgcmVxdWVzdD17c3RhdHVzLnJlcXVlc3RfaWR9IENBTkNFTExFRCByZWFzb249e3N0YXR1cy5yZWFzb259JywgVHJ1ZSkKICAgICAgICAgICAgICAgIGVsaWYgc3RhdHVzLnN0YXRlID09IEZBSUxFRDoKICAgICAgICAgICAgICAgICAgICByZXR1cm4gc2VsZi5fZW50ZXJfZmFpbGVkX3dhaXQoc3RhdHVzLCBwcm90b2NvbCwgbm93KQogICAgICAgICAgICBzbmFwX2ZuID0gZ2V0YXR0cihwcm90b2NvbCwgJ21jdV9zdGF0dXNfc25hcHNob3QnLCBOb25lKQogICAgICAgICAgICBzbmFwID0gc25hcF9mbihub3c9bm93KSBpZiBjYWxsYWJsZShzbmFwX2ZuKSBlbHNlIE5vbmUKICAgICAgICAgICAgaWYgc25hcCBhbmQgc25hcC5nZXQoJ29ubGluZScpOgogICAgICAgICAgICAgICAga2V5X3NlcSA9IChzbmFwLmdldCgnYm9vdF9pZCcpLCBzbmFwLmdldCgnc2VxdWVuY2UnKSkKICAgICAgICAgICAgICAgIGlmIGtleV9zZXEgIT0gKHNlbGYuX3dhaXRfYm9vdF9pZCwgc2VsZi5fd2FpdF9zZXEpOgogICAgICAgICAgICAgICAgICAgIHNlbGYuX3dhaXRfYm9vdF9pZCwgc2VsZi5fd2FpdF9zZXEgPSBrZXlfc2VxCiAgICAgICAgICAgICAgICAgICAgaWYgc25hcC5nZXQoJ3N0YXRlJykgaW4gKFJFQURZLCBCVVNZKToKICAgICAgICAgICAgICAgICAgICAgICAgc2VsZi5fbm9ybWFsX2NvdW50ICs9IDEKICAgICAgICAgICAgICAgICAgICBlbHNlOgogICAgICAgICAgICAgICAgICAgICAgICBzZWxmLl9zYXdfZmF1bHQgPSBUcnVlCiAgICAgICAgICAgICAgICAgICAgICAgIHNlbGYuX25vcm1hbF9jb3VudCA9IDAKICAgICAgICAgICAgICAgIHJlcSA9IHNlbGYuX2ZhaWxlZF9zdGF0dXMucmVxdWVzdF9pZCBpZiBzZWxmLl9mYWlsZWRfc3RhdHVzIGVsc2Ugc2VsZi5fcmVxdWVzdF9pZAogICAgICAgICAgICAgICAgcnNuID0gc2VsZi5fZmFpbGVkX3N0YXR1cy5yZWFzb24gaWYgc2VsZi5fZmFpbGVkX3N0YXR1cyBlbHNlIDAKICAgICAgICAgICAgICAgIHNlbGYucmVhc29uID0gKGYnUklOR19TSElGVCByZXF1ZXN0PXtyZXF9IEZBSUxFRCByZWFzb249e3Jzbn07ICcKICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgIGYnd2FpdGluZyBNQ1Ugbm9ybWFsIChNQ1U9e3NuYXAuZ2V0KCJzdGF0ZV9uYW1lIil9KScpCiAgICAgICAgICAgICAgICBjYW5fYXV0b19yZXN1bWUgPSBzZWxmLl9zYXdfZmF1bHQgb3IgKAogICAgICAgICAgICAgICAgICAgIHNlbGYuX2ZhaWxlZF9rZXkgaXMgTm9uZSBvciBzZWxmLl9hdXRvX3JldHJ5X2tleSAhPSBzZWxmLl9mYWlsZWRfa2V5KQogICAgICAgICAgICAgICAgaWYgc2VsZi5fbm9ybWFsX2NvdW50ID49IDIgYW5kIGNhbl9hdXRvX3Jlc3VtZToKICAgICAgICAgICAgICAgICAgICBzZWxmLl9yZXN1bWVfZnJvbV9mYWlsZWQocHJvdG9jb2wsIGYnTUNVIHtzbmFwLmdldCgic3RhdGVfbmFtZSIpfScpCiAgICAgICAgICAgICAgICBlbHNlOgogICAgICAgICAgICAgICAgICAgIHJldHVybiBUcnVlCiAgICAgICAgICAgIGVsc2U6CiAgICAgICAgICAgICAgICByZXR1cm4gVHJ1ZQogICAgICAgIGVsaWYgc2VsZi5zdGF0ZSBpbiAoJ0VSUk9SJywgJ1JFQ09WRVJZJyk6CiAgICAgICAgICAgIGlmIHNlbGYuc3RhdGUgPT0gJ0VSUk9SJyBhbmQgc2VsZi5fcmVxdWVzdF9pZCBpcyBub3QgTm9uZToKICAgICAgICAgICAgICAgIGZvciBzdGF0dXMgaW4gc3RhdHVzZXM6CiAgICAgICAgICAgICAgICAgICAgaWYgc3RhdHVzLnJlcXVlc3RfaWQgIT0gc2VsZi5fcmVxdWVzdF9pZCBvciBzdGF0dXMuem9uZSAhPSBzZWxmLnpvbmU6CiAgICAgICAgICAgICAgICAgICAgICAgIGNvbnRpbnVlCiAgICAgICAgICAgICAgICAgICAgaWYgc3RhdHVzLnN0YXRlID09IFJFSkVDVEVEIGFuZCBzdGF0dXMucmVhc29uICE9IDc6CiAgICAgICAgICAgICAgICAgICAgICAgIHJldHVybiBzZWxmLl9yZWxlYXNlX3JlamVjdGVkKHByb3RvY29sLCBzdGF0dXMsIHZpc2libGVfbW0sIHRhcmdldCkKICAgICAgICAgICAgICAgICAgICBpZiBzdGF0dXMuc3RhdGUgPT0gRkFJTEVEOgogICAgICAgICAgICAgICAgICAgICAgICByZXR1cm4gc2VsZi5fZW50ZXJfZmFpbGVkX3dhaXQoc3RhdHVzLCBwcm90b2NvbCwgbm93KQogICAgICAgICAgICAgICAgICAgIGlmIHN0YXR1cy5zdGF0ZSA9PSBET05FOgogICAgICAgICAgICAgICAgICAgICAgICBzZWxmLmNvbXBsZXRlZCA9IFRydWUKICAgICAgICAgICAgICAgICAgICAgICAgc2VsZi5zdGF0ZSwgc2VsZi5yZWFzb24gPSAnUkVBQ1FVSVJFJywgJ1JJTkdfU0hJRlQgRE9ORTogZGlzY2FyZCBvbGQgZnJhbWVzIGFuZCByZWFjcXVpcmUgdGFyZ2V0JwogICAgICAgICAgICAgICAgICAgICAgICByZXR1cm4gVHJ1ZQogICAgICAgICAgICByZXR1cm4gVHJ1ZQogICAgICAgIGVsc2U6CiAgICAgICAgICAgIGZvciBzdGF0dXMgaW4gc3RhdHVzZXM6CiAgICAgICAgICAgICAgICBpZiBzdGF0dXMuem9uZSA9PSBzZWxmLnpvbmUgYW5kIHN0YXR1cy5zdGF0ZSA9PSBGQUlMRUQ6CiAgICAgICAgICAgICAgICAgICAgcmV0dXJuIHNlbGYuX2VudGVyX2ZhaWxlZF93YWl0KHN0YXR1cywgcHJvdG9jb2wsIG5vdykKICAgICAgICBpZiBzZWxmLnN0YXRlID09ICdSRUFDUVVJUkUnOgogICAgICAgICAgICBjdXRvZmYgPSBwcm90b2NvbC5yaW5nX3NoaWZ0X2NoYW5uZWwuZG9uZV9zdGFtcF9ucwogICAgICAgICAgICBpZiBjdXRvZmYgYW5kIChmcmFtZV9zdGFtcF9ucyBpcyBOb25lIG9yIGZyYW1lX3N0YW1wX25zIDw9IGN1dG9mZik6CiAgICAgICAgICAgICAgICBzZWxmLnJlYXNvbiA9ICdSSU5HX1NISUZUIERPTkU6IHdhaXRpbmcgaW1hZ2UgY2FwdHVyZWQgYWZ0ZXIgRE9ORScKICAgICAgICAgICAgICAgIHJldHVybiBUcnVlCiAgICAgICAgICAgIGlmIHRhcmdldCBub3QgaW4gdmlzaWJsZV9tbToKICAgICAgICAgICAgICAgIHNlbGYucmVhc29uID0gJ1JJTkdfU0hJRlQgRE9ORTogdGFyZ2V0IHN0aWxsIGludmlzaWJsZTsgcGFya2VkLCBubyBhZGRpdGlvbmFsIGRpc3BsYWNlbWVudCcKICAgICAgICAgICAgICAgIHJldHVybiBUcnVlCiAgICAgICAgICAgIGlmIG5vdCBwcm90b2NvbC5yZWxlYXNlX3Jpbmdfc2hpZnQoc2VsZi5fcmVxdWVzdF9pZCk6CiAgICAgICAgICAgICAgICByZXR1cm4gc2VsZi5fZXJyb3IoJ2Nhbm5vdCByZWxlYXNlIG1hdGNoaW5nIFJJTkdfU0hJRlQgRE9ORScpCiAgICAgICAgICAgIHNlbGYuX3JlcXVlc3RfaWQgPSBOb25lCiAgICAgICAgICAgIHNlbGYuc3RhdGUsIHNlbGYucmVhc29uID0gJ0lETEUnLCAnZnJlc2ggdGFyZ2V0IHJlYWNxdWlyZWQ7IHJlc3VtZSB2aXN1YWwgZmluZSBhbGlnbm1lbnQnCiAgICAgICAgICAgIHJldHVybiBGYWxzZQogICAgICAgIGlmIHRhcmdldCBpbiB2aXNpYmxlX21tOgogICAgICAgICAgICBzZWxmLl9yZXNldF9taXNzaW5nKCkKICAgICAgICAgICAgcmV0dXJuIEZhbHNlCiAgICAgICAgaWYgbm90IGFsbG93X3NlYXJjaDoKICAgICAgICAgICAgc2VsZi5fcmVzZXRfbWlzc2luZygpCiAgICAgICAgICAgIHJldHVybiBGYWxzZQogICAgICAgIGlmIHNlbGYuZnVsbF9kaXNwbGFjZW1lbnRfbW0gPT0gMDoKICAgICAgICAgICAgc2VsZi5zdGF0ZSwgc2VsZi5yZWFzb24gPSAnV0FJVF9DT05GSUcnLCBmJ3pvbmU9e3NlbGYuem9uZX06IG1lYXN1cmVkIDPihpIxIGRpc3BsYWNlbWVudCBpcyB1bnNldDsgcGFya2VkJwogICAgICAgICAgICByZXR1cm4gVHJ1ZQogICAgICAgIHNvdXJjZSA9IHNlbGYucmVmZXJlbmNlX3JpbmcKICAgICAgICBpZiBzb3VyY2Ugbm90IGluICgxLCAyLCAzKSBvciB0YXJnZXQgbm90IGluICgxLCAyLCAzKSBvciBzb3VyY2UgPT0gdGFyZ2V0OgogICAgICAgICAgICBzZWxmLnJlYXNvbiA9ICd0YXJnZXQgaW52aXNpYmxlOyBubyBjb21wbGV0ZWQvYWxpZ25lZCByZWZlcmVuY2Ugd29ya3N0YXRpb247IHBhcmtlZCcKICAgICAgICAgICAgcmV0dXJuIFRydWUKICAgICAgICBrZXkgPSAoc291cmNlLCB0YXJnZXQpCiAgICAgICAgaWYgc2VsZi5fYXR0ZW1wdGVkID09IGtleToKICAgICAgICAgICAgc2VsZi5yZWFzb24gPSAnY29hcnNlIHNoaWZ0IGFscmVhZHkgYXR0ZW1wdGVkOyBwYXJrZWQgdW50aWwgdGFyZ2V0IHZpc2libGUnCiAgICAgICAgICAgIHJldHVybiBUcnVlCiAgICAgICAgIyDmtojmipYr57yT5Yay77ya5o2i55uu5qCH5ZCO546v5Y+36Lqr5Lu96ZyA6YeN5paw56Gu6K6k77yM5pyq6L+e57ut57y65aSx6Laz5aSf5bin5pWw5ZKM5pe26ZW/5YmN5LiN5Y+RMHgyM+OAggogICAgICAgIGlmIHNlbGYuX21pc3Npbmdfa2V5ICE9IGtleToKICAgICAgICAgICAgc2VsZi5fbWlzc2luZ19rZXksIHNlbGYuX21pc3NpbmdfY291bnQsIHNlbGYuX21pc3Npbmdfc2luY2UgPSBrZXksIDAsIG5vdwogICAgICAgIHNlbGYuX21pc3NpbmdfY291bnQgKz0gMQogICAgICAgIHdhaXRlZCA9IG5vdyAtIHNlbGYuX21pc3Npbmdfc2luY2UKICAgICAgICBpZiBzZWxmLl9taXNzaW5nX2NvdW50IDwgc2VsZi5taXNzaW5nX2ZyYW1lcyBvciB3YWl0ZWQgPCBzZWxmLm1pc3Npbmdfc2VjOgogICAgICAgICAgICBzZWxmLnJlYXNvbiA9IChmJ3Jpbmd7dGFyZ2V0fSBub3QgY29uZmlybWVkIHZpc2libGU7IGRlYm91bmNlICcKICAgICAgICAgICAgICAgICAgICAgICAgICAgZid7c2VsZi5fbWlzc2luZ19jb3VudH0ve3NlbGYubWlzc2luZ19mcmFtZXN9IGZyYW1lcyAnCiAgICAgICAgICAgICAgICAgICAgICAgICAgIGYne3dhaXRlZDouMWZ9L3tzZWxmLm1pc3Npbmdfc2VjOi4xZn1zIGJlZm9yZSBSSU5HX1NISUZUJykKICAgICAgICAgICAgcmV0dXJuIEZhbHNlCiAgICAgICAgZnJhY3Rpb24gPSAoc291cmNlIC0gdGFyZ2V0KSAvIDIuCiAgICAgICAgaWYgYWJzKGZyYWN0aW9uKSAhPSAxIGFuZCBub3Qgc2VsZi5lcXVhbF9zcGFjaW5nOgogICAgICAgICAgICBzZWxmLnJlYXNvbiA9ICdhZGphY2VudCBzaGlmdCByZXF1aXJlcyBtZWFzdXJlZCBlcXVhbCBzcGFjaW5nIGNvbmZpcm1hdGlvbjsgcGFya2VkJwogICAgICAgICAgICByZXR1cm4gVHJ1ZQogICAgICAgIGRpc3RhbmNlID0gcm91bmQoc2VsZi5mdWxsX2Rpc3BsYWNlbWVudF9tbSAqIHNlbGYucmF0aW8gKiBmcmFjdGlvbikKICAgICAgICBpZiBub3QgMSA8PSBhYnMoZGlzdGFuY2UpIDw9IDYwMDoKICAgICAgICAgICAgcmV0dXJuIHNlbGYuX2Vycm9yKCdjYWxpYnJhdGVkIHNoaWZ0IHJvdW5kcyB0byB6ZXJvIG9yIGV4Y2VlZHMgNjAwbW07IGRvIG5vdCBzcGxpdCBjb21tYW5kcycpCiAgICAgICAgaWYgbm90IHByb3RvY29sLmlzX2Nvbm5lY3RlZDoKICAgICAgICAgICAgcmV0dXJuIHNlbGYuX2Vycm9yKCdyaW5nIHNoaWZ0IHJlcXVpcmVzIGNvbm5lY3RlZCBzZXNzaW9uIGFuZCBtYW51YWwgcmVjb3ZlcnknLCBUcnVlKQogICAgICAgIGlmIHNlbGYudGltZV9kczoKICAgICAgICAgICAgZHVyYXRpb24gPSBtYXgoMSwgcm91bmQoc2VsZi50aW1lX2RzICogYWJzKGZyYWN0aW9uKSkpCiAgICAgICAgZWxpZiBzZWxmLnNwZWVkX21tX3MgPiAwOgogICAgICAgICAgICBkdXJhdGlvbiA9IG1heCgxLCBtaW4oMjU1LCByb3VuZChhYnMoZGlzdGFuY2UpIC8gc2VsZi5zcGVlZF9tbV9zICogMTAuKSkpCiAgICAgICAgZWxzZToKICAgICAgICAgICAgZHVyYXRpb24gPSAwCiAgICAgICAgZHgsIGR5ID0gKDAsIGRpc3RhbmNlKSBpZiBzZWxmLnpvbmUgPT0gMyBlbHNlIChkaXN0YW5jZSwgMCkKICAgICAgICByZXF1ZXN0X2lkID0gcHJvdG9jb2wuYWxsb2NhdGVfcmluZ19zaGlmdF9pZCgpCiAgICAgICAgc2VsZi5fcmVxdWVzdF9pZCA9IHJlcXVlc3RfaWQKICAgICAgICBzZWxmLl9zZXNzaW9uID0gcHJvdG9jb2wucmluZ19zaGlmdF9zZXNzaW9uCiAgICAgICAgc2VsZi5fYXR0ZW1wdGVkID0ga2V5CiAgICAgICAgc3BlZWQgPSBtaW4oMTAwLiwgYWJzKGRpc3RhbmNlKSAvIChkdXJhdGlvbiAqIC4xKSkgaWYgZHVyYXRpb24gZWxzZSA4MC4KICAgICAgICBzZWxmLnBlbmRpbmcgPSBkaWN0KHBheWxvYWQ9KGR4LCBkeSwgZHVyYXRpb24sIHJlcXVlc3RfaWQpLCBhY2s9RmFsc2UsIHJldHJpZXM9MCwgcXVlcmllcz0wLAogICAgICAgICAgICAgICAgICAgICAgICAgICAgbGFzdF9zZW5kPW5vdywgZGVhZGxpbmU9bm93ICsgNS4gKyBtYXgoMy4sIGFicyhkaXN0YW5jZSkgLyBzcGVlZCArIDIuKSArIDEuKQogICAgICAgIGlmIG5vdCBwcm90b2NvbC5yaW5nX3NoaWZ0KGR4LCBkeSwgZHVyYXRpb24sIHJlcXVlc3RfaWQpOgogICAgICAgICAgICByZXR1cm4gc2VsZi5fZXJyb3IoJ1JJTkdfU0hJRlQgc2VuZCB1bmNlcnRhaW47IG1hbnVhbCByZWNvdmVyeSByZXF1aXJlZCcsIFRydWUpCiAgICAgICAgc2VsZi5zdGF0ZSA9ICdXQUlUX0FDSycKICAgICAgICBzZWxmLnJlYXNvbiA9IChmJ1JJTkdfU0hJRlQgem9uZT17c2VsZi56b25lfSByaW5nPXtzb3VyY2V94oaSe3RhcmdldH0gZmllbGRYWT0oe2R4fSx7ZHl9KSAnCiAgICAgICAgICAgICAgICAgICAgICAgZid0aW1lPXtkdXJhdGlvbn0gcmVxdWVzdD17cmVxdWVzdF9pZH07IHdhaXRpbmcgMHgyNCcpCiAgICAgICAgcmV0dXJuIFRydWUKCgpkZWYgZ2F0ZV92aXN1YWwoZmxvdywgdGFyZ2V0LCB2aXNpYmxlLCBwcm90b2NvbCwgd2FpdGluZz1GYWxzZSk6CiAgICBjb250cm9sbGVyID0gZ2V0YXR0cihmbG93LCAndmlld19zZWFyY2gnLCBOb25lKQogICAgaWYgY29udHJvbGxlciBpcyBOb25lOgogICAgICAgIHJldHVybiBGYWxzZQogICAgYmxvY2tlZCA9IGNvbnRyb2xsZXIudXBkYXRlKHRhcmdldCwgdmlzaWJsZSwgcHJvdG9jb2wsIGFsbG93X3NlYXJjaD1ub3Qgd2FpdGluZywKICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICBmcmFtZV9zdGFtcF9ucz1nZXRhdHRyKGZsb3csICdmcmFtZV9zdGFtcF9ucycsIE5vbmUpKQogICAgaWYgYmxvY2tlZDoKICAgICAgICBmbG93Lmxhc3RfbW0gPSBOb25lCiAgICAgICAgZmxvdy5fZHpfY291bnQgPSAwCiAgICAgICAgZmxvdy5fcmVhc29uID0gY29udHJvbGxlci5yZWFzb24KICAgICAgICBpZiBoYXNhdHRyKGZsb3csICdyZWFzb24nKToKICAgICAgICAgICAgZmxvdy5yZWFzb24gPSBjb250cm9sbGVyLnJlYXNvbgogICAgICAgIGlmIGhhc2F0dHIoZmxvdywgJ3h5eicpOgogICAgICAgICAgICBmbG93Lnh5eiA9IGZsb3cucG9pbnQgPSBOb25lCiAgICBpZiBjb250cm9sbGVyLmNvbXBsZXRlZCBvciBjb250cm9sbGVyLnJlc3VtZWQ6CiAgICAgICAgaWRlbnRpdHkgPSBnZXRhdHRyKGZsb3csICdpZGVudGl0eScsIE5vbmUpCiAgICAgICAgaWYgaWRlbnRpdHkgaXMgbm90IE5vbmU6CiAgICAgICAgICAgIGlkZW50aXR5LnJlc2V0KCkKICAgICAgICBlbGlmIGdldGF0dHIoZmxvdywgJ3Nsb3RfdHJhY2tlcicsIE5vbmUpIGlzIG5vdCBOb25lOgogICAgICAgICAgICBmbG93LnNsb3RfdHJhY2tlci5yZXNldCgpCiAgICAgICAgZmxvdy5fc2xvdF9sYWJlbHMsIGZsb3cuX3Nsb3RfcHggPSBbXSwge30KICAgICAgICBpZiBoYXNhdHRyKGZsb3csICd5YXdfZmlsdGVyJyk6CiAgICAgICAgICAgIGZsb3cueWF3X2ZpbHRlci5yZXNldCgpCiAgICBpZiBjb250cm9sbGVyLnJlc3VtZWQ6CiAgICAgICAgaWYgZ2V0YXR0cihmbG93LCAnX3NlbmRfdDAnLCBOb25lKSBpcyBub3QgTm9uZToKICAgICAgICAgICAgZmxvdy5fc2VuZF90MCA9IHRpbWUudGltZSgpCiAgICAgICAgaWYgZ2V0YXR0cihmbG93LCAnc2VudF9hdCcsIE5vbmUpIGlzIG5vdCBOb25lIGFuZCBjYWxsYWJsZShnZXRhdHRyKGZsb3csICdjbG9jaycsIE5vbmUpKToKICAgICAgICAgICAgZmxvdy5zZW50X2F0ID0gZmxvdy5jbG9jaygpCiAgICByZXR1cm4gYmxvY2tlZAo='

if __name__ == '__main__':
    ws = Path(sys.argv[1]) if len(sys.argv) > 1 else Path.home() / 'project_ws'
    apply_patch(
        ws,
        base64.b64decode(PROTO_B64).decode('utf-8'),
        base64.b64decode(CTRL_B64).decode('utf-8'),
    )
    print('[DONE] Surgical FAILED-wait-and-resume fix applied successfully.')

    # Inline smoke verification on NX runtime
    sys.path.insert(0, str(ws / 'src/agv_vision'))
    from unittest.mock import Mock
    from agv_vision.mcu_heartbeat import McuHeartbeat, READY, BUSY, FAULT
    from agv_vision.ring_shift_protocol import RingShiftStatus, WAIT_TAIL, FAILED, DONE
    from agv_vision.ring_shift_controller import RingShiftController
    from agv_vision.serial_protocol import STM32Protocol

    proto = STM32Protocol()
    proto._connected, proto._serial = True, Mock(is_open=True)
    ctrl = RingShiftController(zone=3, full_displacement_mm=-300.0, ratio=0.7, speed_mm_s=300.0)
    ctrl.record_completion(1)
    proto.mcu_status_monitor.observe(McuHeartbeat(1, BUSY, 0x00FB, 1), link_session=proto.ring_shift_session, now=0.0)
    assert ctrl.update(3, {}, proto, now=0.0) is True and ctrl.state == 'WAIT_ACK'
    proto.ring_shift_channel.push(RingShiftStatus(1, WAIT_TAIL, 0, 3))
    assert ctrl.update(3, {}, proto, now=0.1) is True and ctrl.state == 'WAIT_TAIL'
    proto.ring_shift_channel.push(RingShiftStatus(1, FAILED, 5, 3))
    assert ctrl.update(3, {}, proto, now=0.2) is True and ctrl.state == 'FAILED'
    proto.mcu_status_monitor.observe(McuHeartbeat(1, FAULT, 0x00FB, 2), link_session=proto.ring_shift_session, now=0.5)
    assert ctrl.update(3, {}, proto, now=0.5) is True and ctrl.state == 'FAILED'
    proto.mcu_status_monitor.observe(McuHeartbeat(1, READY, 0x00FB, 3), link_session=proto.ring_shift_session, now=1.0)
    assert ctrl.update(3, {}, proto, now=1.0) is True and ctrl.state == 'FAILED'
    proto.mcu_status_monitor.observe(McuHeartbeat(1, READY, 0x00FB, 4), link_session=proto.ring_shift_session, now=1.5)
    assert ctrl.update(3, {}, proto, now=1.5) is True and ctrl.state == 'WAIT_ACK' and ctrl._request_id == 2
    print('[VERIFY] NX live verification passed: FAILED -> FAULT wait -> READY auto-resume -> request=2 sent!')
