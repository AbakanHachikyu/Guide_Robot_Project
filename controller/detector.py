"""YOLOv8 COCO, ONNX Runtime, letterbox + class-aware person NMS."""
from pathlib import Path
import cv2
import numpy as np
from control import Detection

class PersonDetector:
    def __init__(self, path=None):
        import onnxruntime as ort
        model=Path(path or Path(__file__).parent/'models/yolov8n.onnx')
        if not model.is_file():raise FileNotFoundError(f'Run setup.sh first: {model}')
        opts=ort.SessionOptions();opts.intra_op_num_threads=2;opts.inter_op_num_threads=1
        self.session=ort.InferenceSession(str(model),sess_options=opts,providers=['CPUExecutionProvider'])
        self.input=self.session.get_inputs()[0]
        self.h=int(self.input.shape[2]);self.w=int(self.input.shape[3])

    def detect(self,bgr):
        h,w=bgr.shape[:2]
        ratio=min(self.w/w,self.h/h)
        nw,nh=round(w*ratio),round(h*ratio)
        x,y=(self.w-nw)//2,(self.h-nh)//2
        pad=np.full((self.h,self.w,3),114,dtype=np.uint8)
        pad[y:y+nh,x:x+nw]=cv2.resize(bgr,(nw,nh),interpolation=cv2.INTER_LINEAR)
        inp=np.ascontiguousarray(cv2.cvtColor(pad,cv2.COLOR_BGR2RGB).transpose(2,0,1)[None],dtype=np.float32)/255
        data=np.asarray(self.session.run(None,{self.input.name:inp})[0])[0]
        if data.shape[0]==84:data=data.T
        if data.shape[1]!=84:raise ValueError(f'Unexpected YOLOv8 output shape: {data.shape}')
        # COCO class 0 is person. Strictly >0.5 and highest scoring class is person.
        keep=(data[:,4]>.5)&(np.argmax(data[:,4:],axis=1)==0)
        data=data[keep]
        boxes=[]; conf=[]
        for cx,cy,bw,bh,p,*_ in data:
            l=max(0.,(cx-bw/2-x)/ratio);t=max(0.,(cy-bh/2-y)/ratio)
            r=min(float(w-1),(cx+bw/2-x)/ratio);b=min(float(h-1),(cy+bh/2-y)/ratio)
            if r>l and b>t:boxes.append([float(l),float(t),float(r-l),float(b-t)]);conf.append(float(p))
        if not boxes:return []
        ids=np.asarray(cv2.dnn.NMSBoxes(boxes,conf,.5,.45)).reshape(-1)
        return [Detection(boxes[i][0],boxes[i][1],boxes[i][0]+boxes[i][2],boxes[i][1]+boxes[i][3],conf[i]) for i in ids]

def annotate(bgr, detections, target, status):
    img=bgr.copy()
    for d in detections:
        active=d==target
        color=(0,255,0) if active else (0,160,255)
        p=(int(d.x1),int(d.y1));q=(int(d.x2),int(d.y2))
        cv2.rectangle(img,p,q,color,2)
        cv2.putText(img,f'person {d.confidence:.2f}'+(' FOLLOW' if active else ''),(p[0],max(18,p[1]-7)),cv2.FONT_HERSHEY_SIMPLEX,.55,color,2)
    cv2.putText(img,status,(10,28),cv2.FONT_HERSHEY_SIMPLEX,.65,(255,255,255),2)
    return img
