"""轻量模型的精度门槛和整圆输入；不连接设备。"""
import hashlib
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from agv_vision.light_ring_digit_reader import LightRingDigitReader, normalize_ring
from agv_vision.ring_digit_reader import RingDigitReader


class LightReaderContractTests(unittest.TestCase):
    def reader(self, logits, threshold=.99):
        reader=LightRingDigitReader('/unused')
        reader.manifest=dict(threshold=threshold,margin=.5)
        reader.sessions=[]
        for values in logits:
            session=Mock()
            session.get_inputs.return_value=[Mock(name='image')]
            session.run.return_value=[np.array(values,np.float32)]
            reader.sessions.append(session)
        return reader

    def test_models_must_agree_and_both_pass_threshold(self):
        reader=self.reader([[[0,12,0,0],[0,12,0,0],[0,12,0,0]],
                            [[0,12,0,0],[0,0,12,0],[0,2,0,0]]])
        result=reader.predict_normalized([np.zeros((64,64))]*3)
        self.assertEqual(result[0][0],1)
        self.assertEqual(result[1:],[(None,0.),(None,0.)])

    def test_reject_class_never_becomes_a_ring(self):
        reader=self.reader([[[12,0,0,0]],[[12,0,0,0]]])
        self.assertEqual(reader.predict_normalized([np.zeros((64,64))]),[(None,0.)])

    def test_each_digit_uses_its_own_calibrated_threshold(self):
        reader=self.reader([[[0,6,0,0],[0,0,6,0]],[[0,6,0,0],[0,0,6,0]]])
        reader.manifest['thresholds']={'1':.9999,'2':.99,'3':.999}
        result=reader.predict_normalized([np.zeros((64,64))]*2)
        self.assertIsNone(result[0][0])
        self.assertEqual(result[1][0],2)

    def test_manifest_threshold_cannot_be_relaxed_by_legacy_ocr_default(self):
        reader=self.reader([[[0,6,0,0]],[[0,6,0,0]]],threshold=.9999)
        reader.requested_threshold=.92
        self.assertEqual(reader.predict_normalized([np.zeros((64,64))]),[(None,0.)])

    def test_context_keeps_disconnected_ink(self):
        frame=np.full((160,160),240,np.uint8)
        cv2.circle(frame,(80,80),65,0,3)
        cv2.putText(frame,'3',(72,88),cv2.FONT_HERSHEY_SIMPLEX,.8,0,2)
        frame[68:93,80:83]=240
        patch=normalize_ring(frame,80,80,65)
        self.assertEqual(patch.shape,(64,64))
        self.assertGreater(np.count_nonzero(patch[24:40,24:40]<.5),2)

    def test_blank_and_clipped_context_are_rejected(self):
        self.assertIsNone(normalize_ring(np.full((160,160),240,np.uint8),80,80,65))
        self.assertIsNone(normalize_ring(np.zeros((160,160),np.uint8),5,5,65))

    def test_legacy_reader_dispatches_only_for_explicit_light_manifest(self):
        with TemporaryDirectory() as directory:
            path=Path(directory)/'manifest.json'
            path.write_text(json.dumps(dict(backend='tiny_digit_ensemble')))
            reader=RingDigitReader(directory)
            self.assertIsInstance(reader._light_reader,LightRingDigitReader)
            reader._light_reader=Mock()
            reader.read(None,1,2,3)
            reader._light_reader.read.assert_called_once_with(None,1,2,3)


MODEL_DIR=Path(__file__).resolve().parents[1]/'models/ring_digit_cnn_v4'
FIELD_MODEL_DIR=Path(__file__).resolve().parents[1]/'models/ring_digit_cnn_v5'
FIELD_CAPTURE=Path(__file__).resolve().parents[2]/'captures/usb_20261115_011552_791.jpg'


@unittest.skipUnless((MODEL_DIR/'manifest.json').is_file(),'需要已训练的候选模型')
class ActualTinyModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.reader=LightRingDigitReader(MODEL_DIR, max_models=2)
        cls.reader.load()

    def test_real_onnx_uses_two_views_and_two_networks(self):
        self.assertEqual(len(self.reader.sessions),2)
        for session in self.reader.sessions:
            self.assertEqual(session.get_inputs()[0].shape[1:],[2,64,64])

    def test_actual_positive_examples_are_accepted(self):
        from evaluate_ring_digit_cnn import scene
        self.assertEqual(self.reader.read(scene(1),80,80,65)[0],1)
        self.assertEqual(self.reader.read(scene(3,turns=1),80,80,65)[0],3)

    def test_previous_occluded_three_is_never_one(self):
        from evaluate_ring_digit_cnn import scene
        actual,_=self.reader.read(scene(3,occlusion=3),80,80,65)
        self.assertIn(actual,(None,3))

    def test_tampered_weights_are_rejected(self):
        with TemporaryDirectory() as directory:
            target=Path(directory)
            manifest=self.reader.manifest
            (target/'manifest.json').write_text(json.dumps(manifest))
            (target/manifest['models'][0]['file']).write_bytes(b'tampered')
            with self.assertRaisesRegex(RuntimeError,'SHA256'):
                LightRingDigitReader(target).load()


@unittest.skipUnless((FIELD_MODEL_DIR/'manifest.json').is_file(),'需要现场微调模型v5')
class FieldTinyModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.reader=LightRingDigitReader(FIELD_MODEL_DIR)
        cls.reader.load()

    def test_v5_uses_field_capture_training_and_relaxed_thresholds(self):
        self.assertIn('field captures',self.reader.manifest['training_data'])
        self.assertEqual(self.reader.manifest['thresholds'],{'1':.75,'2':.75,'3':.75})
        self.assertEqual(self.reader.manifest['margin'],.35)

    @unittest.skipUnless(FIELD_CAPTURE.is_file(),'需要现场采集图 captures/')
    def test_field_capture_reads_all_three_rings(self):
        from agv_vision.ring_detector import RingDetector
        frame=cv2.imread(str(FIELD_CAPTURE))
        self.assertIsNotNone(frame)
        detector=RingDetector(dict(center_x=320,center_y=240,min_radius=20,max_radius=180,
                                   min_dist=30,hough_param1=100.,hough_param2=.85))
        result=detector.process_frame(frame)
        centers=sorted(result['centers_3'],key=lambda center:center[0])
        labels=[]
        for cx,cy in centers:
            radii=[float(r) for x,y,r in result['circles']
                   if np.hypot(x-cx,y-cy)<=max(5.,.2*r)]
            labels.append(self.reader.read(frame,cx,cy,max(radii))[0])
        self.assertEqual(labels,[1,2,3])


if __name__=='__main__':
    unittest.main()
