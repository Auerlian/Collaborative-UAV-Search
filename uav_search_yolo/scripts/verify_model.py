#!/usr/bin/env python3
import argparse,json,time
from pathlib import Path
import cv2,numpy as np,torch,ultralytics
from ultralytics import YOLO
R=Path(__file__).resolve().parents[1];ap=argparse.ArgumentParser();ap.add_argument('--image',type=Path);ap.add_argument('--weights',type=Path,default=R/'models/best_optimized.pt');a=ap.parse_args()
model=YOLO(str(a.weights));assert model.task=='detect' and model.names=={0:'game_figure'}
image=cv2.imread(str(a.image)) if a.image else np.zeros((480,640,3),dtype=np.uint8)
if image is None:raise SystemExit('Could not load image')
device=0 if torch.cuda.is_available() else 'cpu';started=time.monotonic();r=model.predict(image,imgsz=640,conf=.25,device=device,verbose=False)[0]
if device!='cpu':torch.cuda.synchronize()
print(json.dumps({'weights':str(a.weights),'names':model.names,'torch':torch.__version__,'ultralytics':ultralytics.__version__,'device':str(device),'cuda':torch.version.cuda,'gpu':torch.cuda.get_device_name(0)if torch.cuda.is_available()else None,'static_image':str(a.image)if a.image else 'synthetic black smoke test','inference_ms_including_initialization':round((time.monotonic()-started)*1000,2),'detections':[{'xyxy':b,'confidence':c,'class_id':int(k)}for b,c,k in zip(r.boxes.xyxy.tolist(),r.boxes.conf.tolist(),r.boxes.cls.tolist())]}))
