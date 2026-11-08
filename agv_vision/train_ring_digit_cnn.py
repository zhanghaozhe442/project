"""合成印刷数字训练：字体家族分割、独立校准、高精度拒识、ONNX导出。"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import torch
from torch import nn

from light_ring_digit_reader import normalize_ring, model_input

ROOT = Path(__file__).resolve().parent


class DigitCNN(nn.Module):
    def __init__(self):
        super().__init__()
        self.features = nn.Sequential(
            nn.Conv2d(2, 12, 3, padding=1), nn.BatchNorm2d(12), nn.LeakyReLU(.1), nn.MaxPool2d(2),
            nn.Conv2d(12, 24, 3, padding=1), nn.BatchNorm2d(24), nn.LeakyReLU(.1), nn.MaxPool2d(2),
            nn.Conv2d(24, 32, 3, padding=1), nn.BatchNorm2d(32), nn.LeakyReLU(.1), nn.MaxPool2d(2))
        self.head = nn.Sequential(nn.Flatten(), nn.Linear(32*8*8, 48), nn.LeakyReLU(.1),
                                  nn.Dropout(.05), nn.Linear(48, 4))

    def forward(self, image):
        return self.head(self.features(image))


def font_partitions():
    roots = ['/usr/share/fonts/truetype/dejavu', '/usr/share/fonts/truetype/liberation2',
             '/usr/share/fonts/truetype/freefont', '/usr/share/fonts/opentype/urw-base35']
    fonts = sorted(p for root in roots for p in Path(root).glob('*')
                   if p.suffix.lower() in ('.ttf', '.otf') and not any(
                       word in p.name for word in ('Math', 'Symbols', 'D050', 'Z003')))
    def split(path):
        if path.name.startswith(('FreeMono', 'C059')):
            return 'calibration'
        if path.name.startswith(('NimbusMono', 'DejaVuSerif')):
            return 'test'
        return 'train'
    parts = {key: [str(p) for p in fonts if split(p) == key]
             for key in ('train', 'calibration', 'test')}
    assert all(parts.values())
    return parts


def glyphs(fonts, hershey=False):
    output = []
    for path in fonts:
        font = ImageFont.truetype(path, 30)
        for char in '0123456789ABDEHXYZ':
            tile = Image.new('L', (80, 80), 0)
            draw = ImageDraw.Draw(tile)
            box = draw.textbbox((0, 0), char, font=font)
            draw.text((40-(box[2]+box[0])/2, 40-(box[3]+box[1])/2), char, font=font, fill=255)
            ink = np.asarray(tile)
            yy, xx = np.nonzero(ink)
            if len(xx):
                output.append((char, ink[yy.min():yy.max()+1, xx.min():xx.max()+1].copy()))
    if hershey:
        for font in (cv2.FONT_HERSHEY_SIMPLEX,cv2.FONT_HERSHEY_DUPLEX,
                     cv2.FONT_HERSHEY_COMPLEX,cv2.FONT_HERSHEY_PLAIN):
            for thickness in (1,2,3):
                for char in '0123456789ABDEHXYZ':
                    tile=np.zeros((80,80),np.uint8)
                    size,_=cv2.getTextSize(char,font,1.2,thickness)
                    cv2.putText(tile,char,(40-size[0]//2,40+size[1]//2),font,1.2,255,thickness,cv2.LINE_AA)
                    yy,xx=np.nonzero(tile)
                    if len(xx):
                        output.append((char,tile[yy.min():yy.max()+1,xx.min():xx.max()+1].copy()))
    return output


def generate(count, fonts, seed, name, hershey=False):
    rng = np.random.default_rng(seed)
    bank = glyphs(fonts,hershey=hershey)
    positives = {label: [image for char, image in bank if char == str(label)] for label in (1,2,3)}
    negatives = [image for char, image in bank if char not in '123']
    images = np.empty((count,64,64), np.uint8)
    labels = np.empty(count, np.int64)
    truth = np.empty(count, np.int64)
    damage = np.zeros(count,np.float32)
    for i in range(count):
        label = int(rng.choice(4, p=[.4,.2,.2,.2]))
        kind = rng.choice(('symbol','occluded','empty'), p=[.45,.4,.15]) if label == 0 else 'valid'
        glyph_label = int(rng.integers(1,4)) if kind == 'occluded' else label
        truth[i]=glyph_label
        ink = (positives[glyph_label][int(rng.integers(len(positives[glyph_label])))]
               if glyph_label else negatives[int(rng.integers(len(negatives)))])
        bg = float(rng.uniform(170,255))
        fg = float(rng.uniform(0,min(110,bg-50)))
        frame = np.full((160,160), bg, np.float32)
        radius = float(rng.uniform(52,70))
        thickness = int(rng.integers(1,9 if hershey else 5))
        if hershey and rng.random()<.5:
            for factor,value in ((1.,fg),(.877,bg),(.754,fg),(.631,bg),(.508,fg),(.385,bg)):
                cv2.circle(frame,(80,80),int(radius*factor),value,-1,cv2.LINE_AA)
        else:
            for factor in (1., .76, .51):
                cv2.circle(frame,(80,80),int(radius*factor),fg,thickness,cv2.LINE_AA)
        if kind != 'empty':
            height = int(rng.integers(14,35))
            width = max(3,int(ink.shape[1]*height/ink.shape[0]*rng.uniform(.8,1.2)))
            resized = cv2.resize(ink,(width,height),interpolation=cv2.INTER_CUBIC).astype(np.float32)/255.
            if kind == 'occluded':
                original_ink=float(resized.sum())
                if rng.random() < .5:
                    cut = int(rng.integers(1,max(2,width//2)))
                    start = int(rng.integers(0,max(1,width-cut+1)))
                    resized[:,start:start+cut]=0
                else:
                    cut = int(rng.integers(max(1,height//8),max(2,height//2)))
                    start = int(rng.integers(0,max(1,height-cut+1)))
                    resized[start:start+cut,:]=0
                damage[i]=1-float(resized.sum())/max(1e-6,original_ink)
                if damage[i] <= .30:
                    label=glyph_label
            x = int(80-width//2+rng.uniform(-10,10))
            y = int(80-height//2+rng.uniform(-8,8))
            area=frame[y:y+height,x:x+width]
            frame[y:y+height,x:x+width]=area*(1-resized)+fg*resized
        if kind == 'empty' and rng.random() < .65:
            for _ in range(int(rng.integers(1,5))):
                a,b=rng.integers(50,110,size=(2,2))
                cv2.line(frame,tuple(a),tuple(b),fg,int(rng.integers(1,5)))
        # 任意平面朝向及轻微透视/倾斜；整个圆和字一起变换。
        matrix = cv2.getRotationMatrix2D((80,80),float(rng.uniform(0,360)),1.)
        matrix[0,1] += rng.uniform(-.09,.09)
        frame=cv2.warpAffine(frame,matrix,(160,160),borderValue=bg)
        if rng.random() < .4:
            frame=cv2.GaussianBlur(frame,(3,3),float(rng.uniform(.3,.9)))
        frame += rng.normal(0,float(rng.uniform(0,7)),frame.shape).astype(np.float32)
        frame=np.clip(frame,0,255).astype(np.uint8)
        normalized=normalize_ring(frame,80,80,radius)
        if normalized is None:
            normalized=np.ones((64,64),np.float32)
            label=0
        images[i]=np.uint8(np.clip(normalized*255,0,255))
        labels[i]=label
        if (i+1)%10000==0:
            print(f'data {name}: {i+1}/{count}',flush=True)
    return images,labels,truth,damage


def probabilities(model, x, device, batch=512):
    model.eval()
    out=[]
    with torch.inference_mode():
        for start in range(0,len(x),batch):
            image=torch.as_tensor(x[start:start+batch],device=device).float()/255.
            out.append(model(image).softmax(1).cpu().numpy())
    return np.concatenate(out)


def evaluate(probs, labels, threshold, margin=.5):
    pred=probs.argmax(2)
    agreement=(pred==pred[0]).all(0)
    label=pred[0]
    confidence=np.min(probs.max(2),axis=0)
    sorted_scores=np.sort(probs,axis=2)
    margins=(sorted_scores[:,:,-1]-sorted_scores[:,:,-2]).min(0)
    cutoff=(np.asarray([threshold.get(str(i),1.000001) for i in range(4)])[label]
            if isinstance(threshold,dict) else threshold)
    accept=agreement & (label!=0) & (confidence>=cutoff) & (margins>=margin)
    correct=accept & (label==labels)
    wrong=accept & (label!=labels)
    positive=labels!=0
    n=int(accept.sum())
    return dict(total=len(labels),positive=int(positive.sum()),negative=int((~positive).sum()),
                accepted=n,accepted_correct=int(correct.sum()),accepted_wrong=int(wrong.sum()),
                wrong_positive=int((wrong & positive).sum()),false_accept_negative=int((wrong & ~positive).sum()),
                positive_coverage=float(correct.sum()/max(1,positive.sum())),
                accepted_precision=float(correct.sum()/max(1,n)),
                rejected=int((~accept).sum()),
                zero_error_upper95=(float(1-.05**(1/n)) if n and not wrong.any() else None))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--epochs',type=int,default=50)
    p.add_argument('--train-count',type=int,default=60000)
    p.add_argument('--output',default=str(ROOT/'models/ring_digit_cnn'))
    p.add_argument('--device',default='cuda')
    p.add_argument('--resume-dir',default='')
    p.add_argument('--hershey-augmentation',action='store_true')
    args=p.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    if args.device=='cuda' and not torch.cuda.is_available():
        raise RuntimeError('CUDA不可用；请在可访问GPU的环境运行或指定--device cpu')
    device=torch.device(args.device)
    print('device',device,torch.cuda.get_device_name(0) if device.type=='cuda' else '',flush=True)
    if device.type=='cuda':
        torch.backends.cudnn.benchmark=True
    out=Path(args.output); out.mkdir(parents=True,exist_ok=True)
    cache=ROOT/'.training/ring_digit_v1'; cache.mkdir(parents=True,exist_ok=True)
    parts=font_partitions()
    datasets={}
    for name,count,seed,fonts in (
        ('train',args.train_count,121,parts['train']),('validation',6000,222,parts['train']),
        ('calibration',10000,323,parts['calibration']),('test',14000,424,parts['test'])):
        path=cache/f'{name}_{count}.npz'
        label_path=cache/f'{name}_{count}_labels_v3.npz'
        if path.is_file() and label_path.is_file():
            data=np.load(path); x=data['x']
            meta=np.load(label_path); y=meta['train_labels']
        else:
            generated,y,truth,damage=generate(count,fonts,seed,name)
            if path.is_file():
                x=np.load(path)['x']
                if not np.array_equal(x,generated):
                    raise RuntimeError('标签修订改变了原始图像，停止以保护数据划分')
            else:
                x=generated; np.savez_compressed(path,x=x,y=y)
            np.savez_compressed(label_path,train_labels=y,physical_labels=truth,damage=damage)
        two_view=cache/f'{name}_{count}_two_view.npy'
        if two_view.is_file():
            x=np.load(two_view)
        else:
            print('prepare two views',name,flush=True)
            x=np.asarray([np.uint8(np.clip(model_input(image.astype(np.float32)/255.)*255,0,255))
                          for image in x])
            np.save(two_view,x)
        datasets[name]=(x,y)
    (cache/'fonts.json').write_text(json.dumps(parts,indent=2))
    if args.hershey_augmentation:
        for name,count,seed in (('train',15000,1011),('validation',1500,1012)):
            file=cache/f'{name}_hershey_{count}.npz'
            if file.is_file():
                data=np.load(file); ex,ey=data['x'],data['y']
            else:
                ex,ey,truth,damage=generate(count,[],seed,name+'_hershey',hershey=True)
                ex=np.asarray([np.uint8(np.clip(model_input(image.astype(np.float32)/255.)*255,0,255))
                               for image in ex])
                np.savez_compressed(file,x=ex,y=ey,physical_labels=truth,damage=damage)
            old_x,old_y=datasets[name]
            datasets[name]=(np.concatenate([old_x,ex]),np.r_[old_y,ey])
    x,y=datasets['train']; vx,vy=datasets['validation']
    train_x=torch.as_tensor(x,device=device)
    train_y=torch.as_tensor(y,device=device)
    ensemble=[]; histories=[]; models=[]
    for seed in (17,83):
        torch.manual_seed(seed)
        model=DigitCNN().to(device)
        if args.resume_dir:
            model.load_state_dict(torch.load(Path(args.resume_dir)/f'digit_{seed}.pt',
                                             map_location=device,weights_only=True)['state_dict'])
        opt=torch.optim.AdamW(model.parameters(),lr=.0006 if args.resume_dir else .002,weight_decay=.0002)
        scheduler=torch.optim.lr_scheduler.CosineAnnealingLR(opt,args.epochs,eta_min=.00008)
        lossfn=nn.CrossEntropyLoss(weight=torch.tensor([1.3,1.,1.,1.],device=device))
        best=float('inf'); history=[]
        for epoch in range(args.epochs):
            t=time.monotonic(); model.train(); order=torch.randperm(len(x),device=device)
            total=0.; correct=0
            for start in range(0,len(x),512):
                ids=order[start:start+512]
                bx=train_x[ids].float()/255.; by=train_y[ids]
                opt.zero_grad(set_to_none=True)
                logits=model(bx); loss=lossfn(logits,by)
                loss.backward(); opt.step()
                total+=float(loss.detach())*len(ids)
                correct+=int((logits.argmax(1)==by).sum())
            scheduler.step()
            val=probabilities(model,vx,device)
            nll=float(-np.log(np.maximum(val[np.arange(len(vy)),vy],1e-9)).mean())
            row=dict(epoch=epoch+1,loss=total/len(x),train_acc=correct/len(x),
                     val_acc=float((val.argmax(1)==vy).mean()),val_nll=nll,seconds=time.monotonic()-t)
            history.append(row)
            print('epoch',seed,json.dumps(row),flush=True)
            if nll < best:
                best=nll
                torch.save(dict(state_dict=model.state_dict(),seed=seed),out/f'digit_{seed}.pt')
        model.load_state_dict(torch.load(out/f'digit_{seed}.pt',map_location=device,weights_only=True)['state_dict'])
        model.eval()
        histories.append(dict(seed=seed,epochs=history))
        ensemble.append(model)
        model_cpu=model.cpu()
        file=out/f'digit_{seed}.onnx'
        torch.onnx.export(model_cpu,(torch.zeros(1,2,64,64),),str(file),opset_version=17,
                          dynamo=False,input_names=['image'],output_names=['logits'],
                          dynamic_axes={'image':{0:'batch'},'logits':{0:'batch'}})
        models.append(dict(file=file.name,sha256=hashlib.sha256(file.read_bytes()).hexdigest(),
                           bytes=file.stat().st_size,seed=seed))
        model.to(device)
    cp=np.stack([probabilities(m,datasets['calibration'][0],device) for m in ensemble])
    cy=np.load(cache/'calibration_10000_labels_v3.npz')['physical_labels']
    threshold=1.000001
    calibration=None
    # 校准仅用calibration集；测试集不参与阈值选择。
    for value in np.r_[np.arange(.95,1.,.001),.9995,.9999,.99999,1.000001]:
        metrics=evaluate(cp,cy,float(value))
        if metrics['accepted_wrong']==0 and metrics['accepted']>=100:
            threshold=float(value); calibration=metrics; break
    if calibration is None:
        calibration=evaluate(cp,cy,threshold)
    tp=np.stack([probabilities(m,datasets['test'][0],device) for m in ensemble])
    test_truth=np.load(cache/'test_14000_labels_v3.npz')['physical_labels']
    metrics=evaluate(tp,test_truth,threshold)
    manifest=dict(backend='tiny_digit_ensemble',classes=[0,1,2,3],class0='reject/occluded/non-target',
                  input_size=64,input_channels=2,preprocessing='ring_context_and_all_ink_v2',
                  threshold=threshold,margin=.5,models=models,
                  training_data='synthetic printed fonts/rings only; no field images',
                  fonts=parts,calibration=calibration,test=metrics,
                  parameters_per_model=sum(v.numel() for v in ensemble[0].parameters()),
                  epochs=args.epochs,train_count=len(x),opencv=cv2.__version__,torch=torch.__version__)
    manifest['label_policy']='training: reject >30% ink removal; evaluation: original printed digit identity, any other ID is wrong; non-target/empty truth=0'
    manifest['resumed_from']=args.resume_dir or None
    manifest['hershey_augmentation']=args.hershey_augmentation
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    (out/'training_history.json').write_text(json.dumps(histories,indent=2))
    np.savez_compressed(out/'evaluation_predictions.npz',calibration_probabilities=cp,
                        calibration_labels=cy,test_probabilities=tp,test_labels=test_truth)
    print('RESULT',json.dumps(manifest),flush=True)


if __name__=='__main__':
    main()
