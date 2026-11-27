"""环内ROI数字识别与身份缓存；缓存不生成任何缺失环的坐标。"""
from collections import Counter, deque
from pathlib import Path

import cv2
import numpy as np

from agv_vision.async_ring_identifier import AsyncRingIdentifier
from agv_vision.numbered_ring_tracker import NumberedRingTracker
from agv_vision.ring_digit_reader import RingDigitReader


def default_digit_model_dir():
    source=Path(__file__).resolve().parent/'models/ring_digit_cnn_v5'
    if source.is_dir():
        return str(source)
    try:
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory('agv_vision'))/'ring_digit_cnn_v5')
    except (ImportError,LookupError):
        return str(source)


class CachedRingTracker(NumberedRingTracker):
    def __init__(self, confirm_readings=3, change_readings=5, memory_seconds=3., **kwargs):
        if confirm_readings<2 or change_readings<=confirm_readings or memory_seconds<=0:
            raise ValueError('建号至少2次，改号需更多证据，缓存时长必须为正')
        self.confirm_readings=int(confirm_readings)
        self.change_readings=int(change_readings)
        self.history_size=max(self.change_readings+2,self.confirm_readings+2)
        super().__init__(confirm_frames=confirm_readings,memory_seconds=float(memory_seconds),**kwargs)

    def _observe_identity(self, track, material, now):
        if 'ring_id' not in material:
            return
        history=track.setdefault('identity_history',deque(maxlen=self.history_size))
        if now-track.get('last_evidence',float('-inf'))>self.memory_seconds:
            history.clear()
        track['last_evidence']=now
        label,score=material.get('ring_id'),material.get('id_confidence',0.)
        valid=(label in (1,2,3) and np.isfinite(score) and score>=self.min_confidence
               and not material.get('id_conflict'))
        history.append(label if valid else None)
        if not valid:
            return
        # 未确认轨迹保留正在积累的证据；已确认身份只能由同号证据续期。
        if track['id'] is None or track['id']==label:
            track['last_identity_time']=now
        if track['id']==label:
            track['unread']=0
            return
        counts=Counter(value for value in history if value is not None)
        winner,votes=counts.most_common(1)[0]
        runner=max((n for value,n in counts.items() if value!=winner),default=0)
        required=self.confirm_readings if track['id'] is None else self.change_readings
        occupied=any(other is not track and other['id']==winner for other in self._tracks)
        if winner==label and votes>=required and votes-runner>=2 and not occupied:
            track['id']=winner
            track['last_identity_time']=now
            track['unread']=0
            history.clear()
            history.extend([winner]*self.confirm_readings)

    def apply_identifications(self, records):
        # 同一批出现两个相同数字时不抢占旧身份，也不给新轨迹建立重复ID。
        records=[dict(record) for record in records]
        labels=Counter(record.get('ring_id') for record in records if record.get('ring_id') in (1,2,3))
        for record in records:
            if labels[record.get('ring_id')]>1:
                record.update(ring_id=None,id_conflict=True)
        super().apply_identifications(records)


class RingIdentityVision:
    def __init__(self, model_dir='', backend='cnn', confirm_readings=3, change_readings=5,
                 memory_seconds=3., interval=.1, count_confirm_frames=3, match_dist=90.,
                 reader=None, worker=None):
        if backend not in ('cnn','ocr') or interval<0 or count_confirm_frames<2:
            raise ValueError('无效的环号识别配置')
        self.reader=reader or RingDigitReader(model_dir=model_dir or
                          (default_digit_model_dir() if backend=='cnn' else None))
        self.tracker=CachedRingTracker(confirm_readings,change_readings,memory_seconds,
                                      match_dist=match_dist)
        self.interval=float(interval)
        self.count_confirm_frames=int(count_confirm_frames)
        self.worker=worker or AsyncRingIdentifier(self.reader,interval=interval)
        self.visible_count=self.stable_count=0
        self._pending_count=None
        self._count_votes=0
        self.labels=[]
        self.rois=[]
        self.latest_readings=[]
        self.fresh_readings=[]
        self.status='waiting rings'

    @staticmethod
    def centers(result):
        if len(result.get('centers_3',[]))==3:
            return result['centers_3']
        if len(result.get('centers_2',[]))==2:
            return result['centers_2']
        return [(result['center_x'],result['center_y'])] if result.get('detected') else []

    def process(self, frame, result, context=()):
        detections=[dict(cx=float(x),cy=float(y)) for x,y in self.centers(result)]
        self.visible_count=len(detections)
        if self.visible_count!=self._pending_count:
            self._pending_count,self._count_votes=self.visible_count,1
        else:
            self._count_votes+=1
        if self._count_votes>=self.count_confirm_frames:
            self.stable_count=self.visible_count
        self.tracker.update(detections,frame)
        self.fresh_readings=[]
        records=self.worker.poll(context=context)
        previous_samples={track['token']:track['last_sample'] for track in self.tracker._tracks}
        if records:
            self.latest_readings=records
            self.tracker.apply_identifications(records)
        observed=self.tracker.observed_results(detections)
        # 仅公开本次新收到且被当前可见轨迹接受的读数；缓存身份不是数字裸露证据。
        tracks={track['token']:track for track in self.tracker._tracks if not track['missed']}
        for record in records:
            track=tracks.get(record.get('_track_token'))
            if (track is not None and track['revision']==record.get('_track_revision')
                    and track['last_sample']==record.get('_identity_sample')
                    and track['last_sample']>previous_samples[track['token']]):
                self.fresh_readings.append(dict(record))
        self.worker.submit(frame,detections,result,context=context)
        labels={(item['cx'],item['cy']):str(item['slot_id']) for item in observed}
        self.labels=[labels.get((item['cx'],item['cy']),'?') for item in detections]
        self.rois=[]
        if frame is not None:
            for detection,label in zip(detections,self.labels):
                x,y=detection['cx'],detection['cy']
                radii=[float(r) for cx,cy,r in result.get('circles',[]) if np.hypot(cx-x,cy-y)<=max(5.,.2*r)]
                r=max(radii) if radii else result.get('radius',result.get('min_radius',0.))
                left,top=max(0,int(x-r)),max(0,int(y-r))
                right,bottom=min(frame.shape[1],int(x+r)+1),min(frame.shape[0],int(y+r)+1)
                if right>left and bottom>top:
                    self.rois.append(dict(label=label,box=(left,top,right,bottom),
                                          image=frame[top:bottom,left:right].copy()))
        self.status=(f'rings visible={self.visible_count} stable_count={self.stable_count} '
                     f'IDs={self.labels}; cache={self.tracker.memory_seconds:g}s')
        return observed

    def roi_panel(self):
        panel=np.full((150,450,3),230,np.uint8)
        for index,roi in enumerate(self.rois[:3]):
            tile=cv2.resize(roi['image'],(128,128))
            panel[20:148,index*150:index*150+128]=tile
            cv2.putText(panel,'cached ID: '+roi['label'],(index*150+3,15),
                        cv2.FONT_HERSHEY_SIMPLEX,.4,(0,0,0),1)
        return panel

    def reset(self):
        self.worker.close(wait=True)
        self.worker=AsyncRingIdentifier(self.reader,interval=self.interval)
        self.tracker.reset()
        self.visible_count=self.stable_count=0
        self._pending_count=None
        self._count_votes=0
        self.labels=[]; self.rois=[]; self.latest_readings=[]; self.fresh_readings=[]

    def close(self):
        self.worker.close(wait=True)
