"""独立粗加工模块：环内ROI数字+身份缓存放置，YOLO物料框定位抓回。"""
import importlib
from pathlib import Path
import sys
import math
import time

import cv2
import numpy as np

from agv_vision.ring_identity_cache import RingIdentityVision,default_digit_model_dir


def _legacy_module():
    candidates=[Path(__file__).resolve().parents[1]/'test']
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory('agv_vision'))/'tested_scripts')
    except (ImportError,LookupError):
        pass
    for folder in candidates:
        if (folder/'test_ring_place_grab.py').is_file():
            sys.path.insert(0,str(folder))
            return importlib.import_module('test_ring_place_grab')
    raise RuntimeError('找不到粗加工协议/步骤脚本test_ring_place_grab.py')


legacy=_legacy_module()


class RingProcessTask(legacy.RingPlaceGrabTest):
    def __init__(self,args,ros_pub=None,*,protocol=None,frame_size=None):
        from copy import copy
        configured=copy(args)
        configured.ring_id_mode='tracking' # 只复用相机、标定、协议和作业顺序，不启动旧OCR线程。
        super().__init__(configured,ros_pub,protocol=protocol,frame_size=frame_size)
        configured.ring_id_mode='cached digits / YOLO grab'
        self.identity=RingIdentityVision(
            model_dir=getattr(args,'ring_digit_model_dir',''),
            backend=getattr(args,'ring_digit_backend','cnn'),
            confirm_readings=getattr(args,'ring_confirm_readings',3),
            change_readings=getattr(args,'ring_change_readings',5),
            memory_seconds=getattr(args,'ring_cache_sec',3.),
            interval=getattr(args,'ring_digit_interval_sec',.1),match_dist=90.*self.width/640.)
        self.slot_tracker=self.identity.tracker
        self.digit_reader=self.identity.reader
        self.identity_worker=None
        self._last_result={}
        self._last_slots={}
        self._grab_frame=None
        self._last_grab_detection=None

    def _detect_slots(self,result,frame=None):
        tracked=self.identity.process(frame,result)
        self._slot_labels=list(self.identity.labels)
        self._slot_tracking_status=self.identity.status
        self._slot_px={item['slot_id']:(int(round(item['cx'])),int(round(item['cy']))) for item in tracked}
        slots={}
        for item in tracked:
            xyz=self.converter.ring_offset_to_mm(item['cx']-self.detector.center_x,
                    item['cy']-self.detector.center_y,result.get('min_radius',self.args.min_radius))
            if xyz is not None and np.isfinite(xyz[:2]).all():
                slots[item['slot_id']]=(xyz[0],xyz[1])
        return slots

    def _yolo_grab_target(self,frame):
        self._last_grab_detection=None
        if frame is None:
            return None
        self._materials=self.material_detector.detect_all(frame)
        target_color=self.ring_colors[self.target_ring]
        candidates=[item for item in self._materials if item.get('color_id')==target_color
                    and math.isfinite(float(item.get('conf',0.)))
                    and float(item.get('conf',0.))>=self.args.conf]
        if len(candidates)!=1:
            self._reason=f'YOLO color={target_color}: candidates={len(candidates)}; waiting unique material'
            return None
        item=candidates[0]
        box=item.get('box')
        if (box is None or len(box)!=4 or not np.isfinite(box).all() or
                not (0<box[0]<box[2]<frame.shape[1]-1 and 0<box[1]<box[3]<frame.shape[0]-1)):
            self._reason='YOLO target box clipped/invalid; waiting current material'
            return None
        xyz=self.material_detector.box_width_to_mm(box,self.converter)
        if (xyz is None or len(xyz)!=3 or not np.isfinite(xyz).all() or xyz[2]<=0
                or any(not -32768<=value<=32767 for value in xyz[:2])):
            self._reason='YOLO target coordinates invalid'
            return None
        self._last_grab_detection=dict(item)
        return xyz

    def step_grab(self,result=None,slot_mm=None):
        # 不使用slot_mm，也不以缓存环心替代物料位置。
        if self.stm32.is_crane_done:
            self.stm32.is_crane_done=False
            if self._waiting_done:
                self._on_step_done('抓取')
                return
            self._ros_log('忽略YOLO抓回尚未开始时的旧0x43')
        self.last_mm=None
        xyz=self._yolo_grab_target(self._grab_frame)
        if xyz is not None:
            color=self.ring_colors[self.target_ring]
            slot=self.grab_colors.index(color)+1
            self.last_mm=xyz[:2]
            sent=self._send_rawdata_grab(color,xyz[0],xyz[1],xyz[2],target_index=slot)
            self._reason=f'YOLO color={color} slot={slot} XY=({xyz[0]:.1f},{xyz[1]:.1f})mm'
            if sent and not self._waiting_done:
                self._waiting_done=True
                self._send_t0=time.time()
        self._check_timeout('抓取')

    def step_frame(self,frame):
        self._last_result,self._last_slots={},{}
        if self.phase==legacy.PHASE_PLACE:
            self._last_result=self.detector.process_frame(frame)
            self._last_slots=self._detect_slots(self._last_result,frame)
            self.step_place(self._last_result,self._last_slots)
        elif self.phase==legacy.PHASE_GRAB:
            self._grab_frame=frame
            try:
                self.step_grab()
            finally:
                self._grab_frame=None
        done=self.place_count==len(self.place_order) and self.grab_count==len(self.grab_order)
        if self.phase==legacy.PHASE_DONE and not done:
            raise RuntimeError('粗加工动作超时，未完成全部放置和抓回')
        return done

    def draw(self,frame,result=None,slot_mm=None):
        result=self._last_result if result is None else result
        slot_mm=self._last_slots if slot_mm is None else slot_mm
        display=super().draw(frame,result,slot_mm)
        if getattr(self.stm32,'preview_mode',False):
            left=max(0,self.width-300)
            cv2.rectangle(display,(left,0),(self.width-1,27),(25,25,25),-1)
            cv2.putText(display,f'PREVIEW CC={self.cc_count}',(left+4,18),
                        cv2.FONT_HERSHEY_SIMPLEX,.5,(0,220,255),1)
        if self.phase==legacy.PHASE_PLACE:
            for roi in self.identity.rois:
                left,top,right,bottom=roi['box']
                cv2.rectangle(display,(left,top),(right-1,bottom-1),(0,170,255),1)
        if self.phase==legacy.PHASE_GRAB:
            self.material_detector.draw_overlay(display,self._materials,
                        target_color_id=self.ring_colors.get(self.target_ring))
        return display

    def restart(self):
        super().restart()
        self.identity.reset()
        self._last_result,self._last_slots={},{}
        self._grab_frame=None; self._materials=[]; self._last_grab_detection=None

    def close(self):
        self.identity.close()


def add_arguments(parser):
    parser.add_argument('--ring-digit-backend',choices=('cnn','ocr'),default='cnn')
    parser.add_argument('--ring-digit-model-dir',default='')
    parser.add_argument('--ring-confirm-readings',type=int,default=3)
    parser.add_argument('--ring-change-readings',type=int,default=5)
    parser.add_argument('--ring-cache-sec',type=float,default=3.)
    parser.add_argument('--ring-digit-interval-sec',type=float,default=.1)
    return parser


def main(argv=None):
    import argparse
    import json
    from collections import deque
    from agv_vision.task_code import parse_task_code
    from agv_vision.serial_protocol import STM32Protocol
    parser=add_arguments(argparse.ArgumentParser(description=__doc__))
    source=parser.add_mutually_exclusive_group()
    source.add_argument('--camera',type=int,default=2)
    source.add_argument('--image')
    source.add_argument('--video')
    parser.add_argument('--serial-port',default='',help='显式指定才连接并发送实车串口；默认内存预览')
    parser.add_argument('--task-code',default='412+321+214+312')
    parser.add_argument('--batch',type=int,choices=(1,2),default=1)
    parser.add_argument('--phase',choices=('place','grab'),default='place')
    parser.add_argument('--model',default=str(Path(legacy.PROJECT_DIR)/'best.onnx'))
    parser.add_argument('--res',type=int,choices=(320,640),default=640)
    parser.add_argument('--conf',type=float,default=.25)
    parser.add_argument('--frames',type=int,default=0)
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--output',default='',help='保存PNG与同名JSON报告的路径前缀')
    cli=parser.parse_args(argv)
    parsed=parse_task_code(cli.task_code)
    if not parsed or not parsed['parse_ok']:
        parser.error('任务码必须是有效的四组三位数字')
    if cli.frames<0:
        parser.error('--frames 不能为负数')
    if cli.headless and cli.image and cli.frames==0:
        cli.frames=30
    colors=parsed[f'batch{cli.batch}_colors']
    positions=parsed[f'batch{cli.batch}_positions']
    mapping=dict(zip(positions,colors))
    args=legacy.parse_args(['--colors',*[str(mapping[r]) for r in (1,2,3)],
                            '--positions','1','2','3','--grab-colors',*map(str,colors),
                            '--model',cli.model,'--res',str(cli.res),'--conf',str(cli.conf)])
    for name in ('ring_digit_backend','ring_digit_model_dir','ring_confirm_readings',
                 'ring_change_readings','ring_cache_sec','ring_digit_interval_sec'):
        setattr(args,name,getattr(cli,name))
    class Capture:
        is_open=True
        def __init__(self): self.frames=deque(maxlen=200); self.count=0
        def write(self,data): self.frames.append(bytes(data).hex(' ')); self.count+=1; return len(data)
        def flush(self): pass
        def close(self): self.is_open=False
    protocol=STM32Protocol(port=cli.serial_port or '/preview')
    capture=None
    if cli.serial_port:
        if not protocol.connect():
            raise RuntimeError('串口连接失败: '+cli.serial_port)
    else:
        capture=Capture(); protocol._serial=capture; protocol._connected=True
        protocol.preview_mode=True
    flow=cap=None
    try:
        flow=RingProcessTask(args,protocol=protocol)
        if cli.phase=='place': flow.digit_reader.load()
        if cli.phase=='grab':
            flow.phase=legacy.PHASE_GRAB
            flow.place_count=len(flow.place_order)
            flow.target_ring=flow.grab_order[0]
        still=cv2.imread(cli.image) if cli.image else None
        if cli.image and still is None:
            raise RuntimeError('无法读取图片: '+cli.image)
        if still is None:
            cap=cv2.VideoCapture(cli.video if cli.video else cli.camera,
                                 cv2.CAP_ANY if cli.video else cv2.CAP_V4L2)
            if not cap.isOpened():
                raise RuntimeError('无法打开视频或相机')
            if not cli.video:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH,cli.res)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT,cli.res*3//4)
        count=0; display=None
        while cli.frames==0 or count<cli.frames:
            started=time.monotonic()
            if still is not None:
                frame=still.copy()
            else:
                ok,frame=cap.read()
                if not ok: break
            width,height=cli.res,cli.res*3//4
            if frame.shape[:2]!=(height,width):
                if cli.serial_port:
                    raise RuntimeError('图像尺寸不匹配标定，停止发送坐标')
                ratio=min(width/frame.shape[1],height/frame.shape[0])
                resized=cv2.resize(frame,(int(frame.shape[1]*ratio),int(frame.shape[0]*ratio)))
                frame=np.full((height,width,3),240,np.uint8)
                frame[:resized.shape[0],:resized.shape[1]]=resized
            done=flow.step_frame(frame)
            display=flow.draw(frame)
            count+=1
            if not cli.headless:
                cv2.imshow('Ring ROI cached IDs / YOLO grab - '+('SERIAL' if cli.serial_port else 'PREVIEW'),display)
                cv2.imshow('Ring internal ROIs',flow.identity.roi_panel())
                key=cv2.waitKey(1)&255
                if key in (ord('q'),27): break
                if key in (ord('c'),32) and not cli.serial_port:
                    protocol.is_crane_done=True
                if key==ord('r'): flow.restart()
            if done: break
            time.sleep(max(0.,1/30-(time.monotonic()-started)))
        report=dict(frames=count,phase=flow.phase,target_ring=flow.target_ring,
                    visible_count=flow.identity.visible_count,stable_count=flow.identity.stable_count,
                    labels=flow.identity.labels,reason=flow._reason,preview=not bool(cli.serial_port),
                    tx_count=capture.count if capture else None,
                    last_packet=capture.frames[-1] if capture and capture.frames else None)
        if cli.output:
            output=Path(cli.output); output.parent.mkdir(parents=True,exist_ok=True)
            output.with_suffix('.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            if display is not None: cv2.imwrite(str(output.with_suffix('.png')),display)
        print(json.dumps(report,ensure_ascii=False))
    finally:
        if flow is not None: flow.close()
        if cap is not None: cap.release()
        protocol.disconnect()
        if not cli.headless: cv2.destroyAllWindows()


if __name__=='__main__':
    main()
