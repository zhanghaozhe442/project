"""部署前用真实ONNX输出校准，加入独立几何杂物负例，再运行冻结测试集。"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort

from light_ring_digit_reader import model_input, normalize_ring
from train_ring_digit_cnn import evaluate,generate,font_partitions

ROOT=Path(__file__).resolve().parent


def geometric_negatives(count, seed):
    rng=np.random.default_rng(seed)
    output=[]
    for i in range(count):
        bg=int(rng.integers(180,256)); fg=int(rng.integers(0,110))
        frame=np.full((160,160),bg,np.uint8)
        for r in (65,49,33):
            cv2.circle(frame,(80,80),r,fg,int(rng.integers(1,5)))
        x,y=rng.integers(68,93,2); size=int(rng.integers(10,29))
        shade=int(rng.integers(0,170))
        if i%3==0:
            cv2.rectangle(frame,(x-size,y-size),(x+size,y+size),shade,-1)
        elif i%3==1:
            cv2.circle(frame,(x,y),size,shade,-1)
        else:
            cv2.fillPoly(frame,[np.array([[x,y-size],[x+size,y+size],[x-size,y+size]],np.int32)],shade)
        frame=cv2.warpAffine(frame,cv2.getRotationMatrix2D((80,80),float(rng.uniform(0,360)),1.),
                            (160,160),borderValue=bg)
        normalized=normalize_ring(frame,80,80,65)
        output.append(np.uint8(np.clip(model_input(normalized if normalized is not None
                                                  else np.ones((64,64),np.float32))*255,0,255)))
    return np.asarray(output)


def predict(sessions, images):
    all_models=[]
    for session in sessions:
        output=[]
        for index in range(0,len(images),256):
            logits=session.run(None,{'image':images[index:index+256].astype(np.float32)/255.})[0]
            exp=np.exp(logits-logits.max(1,keepdims=True))
            output.append(exp/exp.sum(1,keepdims=True))
        all_models.append(np.concatenate(output))
    return np.stack(all_models)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model-dir',default=str(ROOT/'models/ring_digit_cnn_v2'))
    p.add_argument('--fresh-test',action='store_true')
    args=p.parse_args()
    path=Path(args.model_dir); manifest=json.loads((path/'manifest.json').read_text())
    options=ort.SessionOptions(); options.intra_op_num_threads=2; options.inter_op_num_threads=1
    sessions=[ort.InferenceSession(str(path/m['file']),sess_options=options,
                                  providers=['CPUExecutionProvider']) for m in manifest['models']]
    cache=ROOT/'.training/ring_digit_v1'
    cx=np.load(cache/'calibration_10000_two_view.npy',mmap_mode='r')
    cy=np.load(cache/'calibration_10000_labels_v3.npz')['physical_labels']
    extra=geometric_negatives(2000,565)
    cp=np.concatenate([predict(sessions,cx),predict(sessions,extra)],axis=1)
    cy=np.r_[cy,np.zeros(len(extra),np.int64)]
    thresholds={}
    chosen=cp.argmax(2)
    for label in (1,2,3):
        subset=(chosen==label).all(0)
        thresholds[str(label)]=1.000001
        for value in np.r_[np.arange(.99,1.,.0001),.99999,.999999,1.000001]:
            metrics=evaluate(cp[:,subset],cy[subset],float(value))
            if metrics['accepted_wrong']==0 and metrics['accepted']>=30:
                thresholds[str(label)]=float(value); break
    manifest['threshold']=.99
    manifest['thresholds']=thresholds
    manifest['calibration']=evaluate(cp,cy,thresholds)
    manifest['calibration']['composition']='10000 held-out-font scenes + 2000 geometric negatives'
    # 阈值到此冻结，之后才载入和评估测试集。
    if args.fresh_test:
        tx,_,ty,damage=generate(14000,font_partitions()['test'],20261108,'final_blind_test')
        tx=np.asarray([np.uint8(np.clip(model_input(image.astype(np.float32)/255.)*255,0,255)) for image in tx])
        np.savez_compressed(path/'final_blind_labels.npz',physical_labels=ty,damage=damage)
    else:
        tx=np.load(cache/'test_14000_two_view.npy',mmap_mode='r')
        ty=np.load(cache/'test_14000_labels_v3.npz')['physical_labels']
    test_extra=geometric_negatives(4000,20261109 if args.fresh_test else 676)
    tp=np.concatenate([predict(sessions,tx),predict(sessions,test_extra)],axis=1)
    ty=np.r_[ty,np.zeros(len(test_extra),np.int64)]
    manifest['test']=evaluate(tp,ty,thresholds)
    manifest['test']['composition']='14000 held-out-font scenes + 4000 geometric negatives'
    manifest['test']['fresh_seed']=20261108 if args.fresh_test else None
    manifest['calibration_policy']='both networks agree; per-class minimum probability >= threshold >= .99; margin >= .5; zero calibration errors; test never tunes thresholds'
    (path/'manifest.json').write_text(json.dumps(manifest,indent=2))
    np.savez_compressed(path/'deployment_predictions.npz',calibration_probabilities=cp,
                        calibration_labels=cy,test_probabilities=tp,test_labels=ty)
    print(json.dumps({key:manifest[key] for key in ('thresholds','calibration','test')}))


if __name__=='__main__':
    main()
