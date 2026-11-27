"""缓存稳定性：单帧错号、重复编号、消失和过期不能生成假坐标。"""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock,patch

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from agv_vision.ring_identity_cache import CachedRingTracker,RingIdentityVision


class CachedRingTests(unittest.TestCase):
    def setUp(self):
        self.tracker=CachedRingTracker()
        self.sample=0

    def observe(self,labels,centers=None):
        self.sample+=1
        current=[dict(cx=float(x),cy=100.) for x in (centers or [100+140*i for i in range(len(labels))])]
        self.tracker.update(current)
        records=[dict(item,ring_id=label,id_confidence=.999 if label else 0.,_identity_sample=self.sample)
                 for item,label in zip(current,labels)]
        self.tracker.apply_identifications(records)
        return [item['slot_id'] for item in self.tracker.observed_results(current)]

    def confirm(self,labels):
        for _ in range(3): output=self.observe(labels)
        return output

    def test_three_readings_required_to_initialize(self):
        self.assertEqual(self.observe([3]),[])
        self.assertEqual(self.observe([3]),[])
        self.assertEqual(self.observe([3]),[3])

    def test_one_wrong_digit_keeps_three_confirmed_rings(self):
        self.assertEqual(self.confirm([1,2,3]),[1,2,3])
        self.assertEqual(self.observe([1,2,1]),[1,2,3])
        self.assertEqual(self.observe([1,2,3]),[1,2,3])

    def test_one_rejection_does_not_clear_an_established_id(self):
        self.confirm([2])
        self.assertEqual(self.observe([None]),[2])

    def test_a_new_id_needs_five_consistent_alternative_readings(self):
        self.confirm([3])
        for _ in range(4): self.assertEqual(self.observe([2]),[3])
        self.assertEqual(self.observe([2]),[2])

    def test_repeated_id_at_boot_never_assigns_two_rings_the_same_id(self):
        for _ in range(2): self.assertEqual(self.observe([1,1,3]),[])
        for _ in range(6): self.assertEqual(self.observe([1,1,3]),[3])

    def test_missing_ring_has_no_output_even_while_identity_is_cached(self):
        self.confirm([1,2,3])
        self.assertEqual(self.observe([2,3],centers=[240,380]),[2,3])
        self.assertEqual(self.tracker.get_missing_slots(),[1])

    def test_cache_expires_without_valid_matching_evidence(self):
        with patch('agv_vision.numbered_ring_tracker.time.monotonic',return_value=10.):
            self.confirm([3])
        with patch('agv_vision.numbered_ring_tracker.time.monotonic',return_value=14.):
            self.assertEqual(self.observe([None]),[])

    def test_replayed_background_sample_cannot_create_an_identity(self):
        current=[dict(cx=100.,cy=100.)]
        self.tracker.update(current)
        record=dict(current[0],ring_id=3,id_confidence=.999,_identity_sample=1)
        for _ in range(10): self.tracker.apply_identifications([record])
        self.assertEqual(self.tracker.observed_results(current),[])

    def test_one_missed_hough_frame_does_not_change_debounced_count(self):
        worker=Mock(); worker.poll.return_value=[]
        vision=RingIdentityVision(reader=Mock(),worker=worker)
        frame=np.zeros((240,480,3),np.uint8)
        three=dict(detected=True,centers_3=[(100,100),(240,100),(380,100)],min_radius=20)
        two=dict(detected=True,centers_2=[(240,100),(380,100)],min_radius=20)
        for _ in range(3): vision.process(frame,three)
        self.assertEqual(vision.stable_count,3)
        self.assertEqual(vision.process(frame,two),[])
        self.assertEqual((vision.visible_count,vision.stable_count),(2,3))
        for _ in range(2): vision.process(frame,two)
        self.assertEqual(vision.stable_count,2)

    def test_reset_removes_identity_and_count(self):
        self.confirm([1])
        self.tracker.reset()
        self.assertEqual(self.observe([None]),[])

    def test_roi_uses_outer_circle_at_actual_hough_center(self):
        worker=Mock(); worker.poll.return_value=[]
        vision=RingIdentityVision(reader=Mock(),worker=worker)
        frame=np.zeros((240,480,3),np.uint8)
        vision.process(frame,dict(detected=True,center_x=100,center_y=100,min_radius=10,
                                  circles=[(100,100,10),(100,100,30)]))
        self.assertEqual(vision.rois[0]['box'],(70,70,131,131))
        self.assertEqual(vision.rois[0]['image'].shape,(61,61,3))

    def test_fresh_readings_exclude_cached_missing_and_reentered_tracks(self):
        worker=Mock(); worker.poll.return_value=[]
        vision=RingIdentityVision(reader=Mock(),worker=worker)
        frame=np.zeros((240,480,3),np.uint8)
        result=dict(detected=True,center_x=100,center_y=100,min_radius=20)
        context=('grab',0)
        vision.process(frame,result,context=context)
        detection=worker.submit.call_args.args[1][0]
        record=dict(detection,ring_id=3,id_confidence=.999,_identity_sample=1)
        worker.poll.return_value=[record]
        vision.process(frame,result,context=context)
        self.assertEqual(vision.fresh_readings,[record])
        worker.poll.assert_called_with(context=context)
        self.assertEqual(worker.submit.call_args.kwargs['context'],context)
        vision.process(frame,result,context=context)  # 同一后台样本不能再次当作新读数。
        self.assertEqual(vision.fresh_readings,[])
        worker.poll.return_value=[]
        vision.process(frame,result,context=context)
        self.assertEqual(vision.fresh_readings,[])
        worker.poll.return_value=[dict(record,_identity_sample=2)]
        vision.process(frame,{},context=context)
        self.assertEqual(vision.fresh_readings,[])
        vision.process(frame,result,context=context)
        self.assertEqual(vision.fresh_readings,[])

    def test_place_and_previous_target_results_cannot_be_fresh_grab_evidence(self):
        import time
        from agv_vision.async_ring_identifier import AsyncRingIdentifier
        worker=AsyncRingIdentifier(Mock())
        worker.submit=Mock()
        vision=RingIdentityVision(reader=Mock(),worker=worker)
        frame=np.zeros((240,480,3),np.uint8)
        result=dict(detected=True,center_x=100,center_y=100,min_radius=20)
        vision.process(frame,result)
        detection=worker.submit.call_args.args[1][0]
        record=dict(detection,ring_id=3,id_confidence=.999,_identity_sample=1)
        for old_context in ((),('grab',0)):
            worker._results.put((old_context,time.monotonic(),[record],None))
            vision.process(frame,result,context=('grab',1))
            self.assertEqual(vision.fresh_readings,[])
        worker._results.put((('grab',1),time.monotonic(),[record],None))
        vision.process(frame,result,context=('grab',1))
        self.assertEqual(vision.fresh_readings,[record])


if __name__=='__main__': unittest.main()
