"""Common sensor processing, inference on a latest-frame worker thread."""
import argparse, threading, time, math
import numpy as np
import cv2
from detector import PersonDetector, annotate
from control import Controller, yaw_from_quat

def image_bgr(data,w,h,step,encoding):
    enc=encoding.lower()
    n=4 if enc in ('rgba8','bgra8') else 3
    if enc not in ('rgb8','bgr8','rgba8','bgra8'):raise ValueError(f'Unsupported image format {enc}')
    a=np.frombuffer(data,dtype=np.uint8).reshape(h,step)[:,:w*n].reshape(h,w,n)
    if enc=='rgb8':return cv2.cvtColor(a,cv2.COLOR_RGB2BGR)
    if enc=='rgba8':return cv2.cvtColor(a,cv2.COLOR_RGBA2BGR)
    if enc=='bgra8':return cv2.cvtColor(a,cv2.COLOR_BGRA2BGR)
    return a.copy()

def arguments():
    p=argparse.ArgumentParser()
    p.add_argument('--model');p.add_argument('--hfov',type=float,default=math.pi/2)
    p.add_argument('--person-height',type=float,default=1.7)
    p.add_argument('--desired',type=float,default=1.4)
    p.add_argument('--camera',default='/camera/image_raw');p.add_argument('--scan',default='/scan')
    p.add_argument('--odom',default='/odom');p.add_argument('--cmd',default='/cmd_vel')
    p.add_argument('--debug',default='/guide/debug_image')
    p.add_argument('--status',default='/guide/status');p.add_argument('--error',default='/guide/error')
    p.add_argument('--display',action='store_true',help='show OpenCV RGB view (requires non-headless OpenCV)')
    p.add_argument('--debug-file',help='write latest annotated JPEG; useful headless')
    return p.parse_known_args()[0]

class Runtime:
    def __init__(self,args):
        self.args=args; self.detector=PersonDetector(args.model)
        self.control=Controller(args.desired,args.person_height,args.hfov)
        self.lock=threading.Lock();self.pending=None;self.debug=None;self.stop=threading.Event()
        self.thread=threading.Thread(target=self.worker,daemon=True); self.thread.start()
        self.prev_status=None
    def image(self,bgr):
        with self.lock:self.pending=(bgr,time.monotonic())
    def lidar(self,*scan):
        with self.lock:self.control.on_scan(*scan,time.monotonic())
    def odom(self,x,y,z,w):
        with self.lock:self.control.on_odom(yaw_from_quat(x,y,z,w),time.monotonic())
    def worker(self):
        while not self.stop.is_set():
            with self.lock:
                pending=self.pending;self.pending=None
            if pending is None:
                self.stop.wait(.025);continue
            img,stamp=pending
            try:
                ds=self.detector.detect(img)
                with self.lock:
                    self.control.on_image(ds,img.shape[1],stamp)
                    status=self.control.state;target=self.control.target
                debug=annotate(img,ds,target,status)
                with self.lock:self.debug=debug
            except Exception as e:
                print(f'Inference failed: {e}',flush=True)
                self.stop.wait(.2)
    def tick(self):
        with self.lock:
            cmd=self.control.step(time.monotonic())
            debug=self.debug;self.debug=None
        summary=cmd.state+ (': '+cmd.error if cmd.error else '')
        if summary!=self.prev_status:
            print(summary,flush=True);self.prev_status=summary
        if debug is not None:
            if self.args.debug_file:cv2.imwrite(self.args.debug_file,debug)
            if self.args.display:cv2.imshow('Guide YOLO',debug);cv2.waitKey(1)
        return cmd,debug,summary
