"""独立粗加工模块：数字缓存放置，抓回时检查裸露数字并用YOLO定位物料。"""
import importlib
from pathlib import Path
import sys
import math
import time

import cv2
import numpy as np

# 允许直接运行本文件: 让仓库根(ROS包根)优先于已安装的旧版 agv_vision 包。
_REPO_ROOT=Path(__file__).resolve().parents[1]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0,str(_REPO_ROOT))

from agv_vision.ring_identity_cache import RingIdentityVision,default_digit_model_dir
from agv_vision.ring_view_search import SEARCH_ARGUMENTS, add_arguments as add_view_search_arguments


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
        self.detector.color_detect=False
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
        self._serial_link_up=None
        self.skipped_grab_rings=[]
        self._empty_grab_evidence=None

    def _detect_slots(self,result,frame=None):
        context=('grab',self.grab_idx) if self.phase==legacy.PHASE_GRAB else ()
        tracked=self.identity.process(frame,result,context=context)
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

    def _check_exposed_grab_digit(self):
        """只累计当前目标的新数字读数，不累计缓存标签或重复后台样本。"""
        now=time.monotonic()
        evidence=self._empty_grab_evidence
        if evidence is not None and now-evidence[3]>self.identity.worker.max_age:
            evidence=None
        records=self.identity.fresh_readings
        if records:
            matches=[item for item in records if item.get('ring_id')==self.target_ring]
            item=matches[0] if len(matches)==1 else None
            if (item is None or item.get('id_conflict')
                    or not math.isfinite(float(item.get('id_confidence',0.)))
                    or float(item.get('id_confidence',0.))<self.identity.tracker.min_confidence
                    or item.get('id_source')=='placed material color'):
                evidence=None
            else:
                key=(self.grab_idx,item['_track_token'],item['_track_revision'])
                sample=item['_identity_sample']
                if evidence is None or evidence[0]!=key:
                    evidence=(key,sample,1,now)
                elif sample>evidence[1]:
                    evidence=(key,sample,evidence[2]+1,now)
        self._empty_grab_evidence=evidence
        return 0 if evidence is None else evidence[2]

    def _skip_empty_grab(self):
        ring=self.target_ring
        self.skipped_grab_rings.append(ring)
        self._placed_rings.discard(ring)
        self.grab_count+=1  # 已处理的目标数，包含空环跳过。
        self.grab_idx+=1
        self.stm32.is_crane_done=False
        self._reset_ring_state()
        self._last_grab_detection=None
        self._empty_grab_evidence=None
        message=f'抓回跳过环{ring}：数字{ring}裸露，判定无物料'
        if self.grab_idx>=len(self.grab_order):
            self.phase=legacy.PHASE_DONE
            message+='；全部目标处理完成'
        else:
            self.target_ring=self.grab_order[self.grab_idx]
            message+=f'；切换环{self.target_ring}'
        # 看到空环不代表底盘已对齐该环，保留实际完成工位作为粗移参考。
        self.view_search._reset_missing()
        self._reason=message
        print(message,flush=True)
        self._ros_log(message)

    def step_grab(self,result=None,slot_mm=None):
        # 不使用slot_mm，也不以缓存环心替代物料位置。
        if self._consume_step_done('抓取'):
            return
        search=getattr(self,'view_search',None)
        if search is not None and (search.pending is not None or search.state in ('FAILED','ERROR','RECOVERY')):
            self._search_missing_target({})
            if search.pending is not None or search.state in ('FAILED','ERROR','RECOVERY'):
                self._check_timeout('抓取')
                return
        self.last_mm=None
        if not self._waiting_done and self._grab_frame is not None:
            self._last_result=self.detector.process_frame(self._grab_frame)
            self._last_slots=self._detect_slots(self._last_result,self._grab_frame)
            votes=self._check_exposed_grab_digit()
            if votes:
                # 即使没有物料框，也可通过当前实测环释放粗移后的视觉屏蔽。
                if self.target_ring not in self._last_slots:
                    self.view_search._reset_missing()
                    return
                if self._search_missing_target(self._last_slots):
                    return
                self._reason=(f'ring{self.target_ring} digit exposed: '
                              f'{votes}/{self.identity.tracker.confirm_readings}')
                if votes>=self.identity.tracker.confirm_readings:
                    self._skip_empty_grab()
                return
        xyz=self._yolo_grab_target(self._grab_frame)
        if xyz is None and not self._waiting_done:
            color=self.ring_colors[self.target_ring]
            target_present=any(item.get('color_id')==color for item in self._materials)
            if not target_present:
                if self._search_missing_target({}):
                    return
            elif search is not None:
                search._reset_missing()
        elif xyz is not None and search is not None:
            if self._search_missing_target({self.target_ring:xyz[:2]}):
                return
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

    def _send_circle_centre(self,ox,oy,ring_id,yaw_angle,detail=''):
        # v1: 0x31第三字段是本次车上取料槽号，地面环号仅用于视觉选目标。
        return super()._send_circle_centre(ox,oy,self.place_idx+1,yaw_angle,
                                          detail=f'ground_ring={ring_id} '+detail)

    def step_frame(self,frame):
        self._last_result,self._last_slots={},{}
        tag='放置' if self.phase==legacy.PHASE_PLACE else '抓取'
        if self.phase in (legacy.PHASE_PLACE,legacy.PHASE_GRAB) and self._consume_step_done(tag):
            return self.place_count==len(self.place_order) and self.grab_count==len(self.grab_order)
        if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):
            self._search_missing_target({})
            if self.view_search.pending is not None or self.view_search.state in ('FAILED','ERROR','RECOVERY'):
                self._check_timeout(tag)
                if self.phase==legacy.PHASE_DONE:
                    raise RuntimeError('粗加工等待当前件0x43超时，粗移状态阻塞')
                return False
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
        self.skipped_grab_rings=[]; self._empty_grab_evidence=None

    def _reset_ring_state(self):
        super()._reset_ring_state()
        self._empty_grab_evidence=None

    def _auto_reconnect_serial(self):
        """独立串口模式: 打印断开/重连提示并自动重连；不占用端口时跳过。"""
        if not hasattr(self.stm32,'port'):
            return
        connected=bool(self.stm32.is_connected)
        previous=getattr(self,'_serial_link_up',None)
        if previous is None:
            self._serial_link_up=connected
            return
        if previous and not connected:
            self._serial_link_up=False
            port=getattr(self.stm32,'port','?')
            print(f'⚠️  串口断开: {port}，尝试自动重连...',flush=True)
            self._ros_log(f'WARN serial disconnected: {port}')
        if connected:
            if not self._serial_link_up:
                self._serial_link_up=True
                port=getattr(self.stm32,'port','?')
                print(f'✅ 串口已重连: {port}',flush=True)
                self._ros_log(f'WARN serial reconnected: {port}')
            return
        now=time.time()
        if now-getattr(self,'_last_serial_scan',0.)<legacy.SERIAL_RESCAN_INTERVAL:
            return
        self._last_serial_scan=now
        candidates=(legacy.usb_serial_devices()
                    or ['/dev/ttyUSB0','/dev/ttyUSB1','/dev/ttyACM0','/dev/ttyACM1'])
        for port in candidates:
            if self.stm32.is_connected:
                break
            try:
                self.stm32.disconnect()
                self.stm32.port=port
                if self.stm32.connect():
                    self._serial_link_up=True
                    print(f'✅ 串口已重连: {port}',flush=True)
                    self._ros_log(f'WARN serial reconnected: {port}')
                    break
            except Exception:
                continue

    def close(self):
        self.identity.close()


def add_arguments(parser):
    add_view_search_arguments(parser)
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
    serial_mode=parser.add_mutually_exclusive_group()
    serial_mode.add_argument('--serial-port',default='/dev/ttyACM0',
                             help='实车串口，默认 /dev/ttyACM0，波特率115200')
    serial_mode.add_argument('--preview',action='store_true',help='只在内存中记录封包，不连接串口')
    parser.add_argument('--task-code',default='412+321+214+312')
    parser.add_argument('--batch',type=int,choices=(1,2),default=1)
    parser.add_argument('--phase',choices=('place','grab'),default='place')
    parser.add_argument('--model',default=str(Path(legacy.PROJECT_DIR)/'best.onnx'))
    parser.add_argument('--res',type=int,choices=(320,640),default=640)
    parser.add_argument('--conf',type=float,default=.25)
    parser.add_argument('--frames',type=int,default=0)
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--output',default='',help='保存PNG与同名JSON报告的路径前缀')
    parser.add_argument('--ros',action='store_true',
                        help='发布串口收发记录到ROS2话题 (检测到ROS环境会自动开启)')
    parser.add_argument('--no-ros',action='store_true',help='禁用ROS2话题发布')
    parser.add_argument('--ros-topic',default='/ring_place_grab/serial_log',
                        help='ROS2话题名 (默认 %(default)s)')
    cli=parser.parse_args(argv)
    if cli.preview:
        cli.serial_port=''
    parsed=parse_task_code(cli.task_code)
    if not parsed or not parsed['parse_ok']:
        parser.error('任务码必须是有效的四组三位数字')
    if cli.frames<0:
        parser.error('--frames 不能为负数')
    if cli.headless and cli.image and cli.frames==0:
        cli.frames=30
    colors=parsed[f'batch{cli.batch}_colors']
    positions=parsed[f'batch{cli.batch}_positions']
    args=legacy.parse_args(['--colors',*map(str,colors),
                            '--positions',*map(str,positions),'--grab-colors',*map(str,colors),
                            '--model',cli.model,'--res',str(cli.res),'--conf',str(cli.conf)])
    for name in ('ring_digit_backend','ring_digit_model_dir','ring_confirm_readings',
                 'ring_change_readings','ring_cache_sec','ring_digit_interval_sec',*SEARCH_ARGUMENTS):
        setattr(args,name,getattr(cli,name))
    ros_pub=None
    enable_ros=(not cli.no_ros) and (cli.ros or legacy.ros_available())
    if enable_ros:
        try:
            ros_pub=legacy.RosSerialLogPublisher(topic=cli.ros_topic)
            print(f'✅ ROS2 串口收发记录话题: {cli.ros_topic} (TX/RX)',flush=True)
            print(f'   另开终端查看: ros2 topic echo {cli.ros_topic}',flush=True)
        except Exception as e:
            print(f'⚠️  ROS2 话题初始化失败: {e}',flush=True)
            ros_pub=None
    else:
        print('ℹ️  未启用 ROS2 话题 (加 --ros 可强制启用)',flush=True)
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
        print(f'串口模式: {cli.serial_port} @ {protocol.baud}；放置0x31，抓回0x33，等待真实0x43反馈',flush=True)
    else:
        capture=Capture(); protocol._serial=capture; protocol._connected=True
        protocol.preview_mode=True
        print('PREVIEW：仅记录内存封包，不发送真实串口',flush=True)
    flow=cap=None
    try:
        flow=RingProcessTask(args,ros_pub,protocol=protocol)
        flow.digit_reader.load()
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
                # 与原测试脚本一致：先指定MJPEG，再请求标定分辨率并等待驱动生效。
                legacy.set_camera_resolution(cap,cli.res,cli.res*3//4)
        count=0; display=None
        while cli.frames==0 or count<cli.frames:
            started=time.monotonic()
            flow.frame_stamp_ns=time.time_ns()
            if still is not None:
                frame=still.copy()
            else:
                ok,frame=cap.read()
                if not ok: break
            width,height=cli.res,cli.res*3//4
            if count==0:
                print(f'实际图像: {frame.shape[1]}x{frame.shape[0]}；标定尺寸: {width}x{height}',flush=True)
            if frame.shape[:2]!=(height,width):
                if cli.serial_port:
                    raise RuntimeError(f'实际图像{frame.shape[1]}x{frame.shape[0]}与标定{width}x{height}不匹配，停止发送坐标')
                ratio=min(width/frame.shape[1],height/frame.shape[0])
                resized=cv2.resize(frame,(int(frame.shape[1]*ratio),int(frame.shape[0]*ratio)))
                frame=np.full((height,width,3),240,np.uint8)
                frame[:resized.shape[0],:resized.shape[1]]=resized
            if cli.serial_port:
                flow._auto_reconnect_serial()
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
                    skipped_grab_rings=flow.skipped_grab_rings,
                    visible_count=flow.identity.visible_count,stable_count=flow.identity.stable_count,
                    labels=flow.identity.labels,reason=flow._reason,preview=not bool(cli.serial_port),
                    serial_port=cli.serial_port or None,
                    serial_connected=bool(protocol.is_connected),
                    ros_topic=cli.ros_topic if ros_pub is not None else None,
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
        if ros_pub is not None: ros_pub.shutdown()
        if not cli.headless: cv2.destroyAllWindows()


if __name__=='__main__':
    main()
