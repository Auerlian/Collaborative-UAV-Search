#!/usr/bin/env python3
"""Check scene, dependencies, fixed camera and custom YOLO inference."""
import argparse,hashlib,json,subprocess,sys,xml.etree.ElementTree as ET
from pathlib import Path
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(R))
ap=argparse.ArgumentParser();ap.add_argument('--image',type=Path,help='Optional legal 640x480 test image');args=ap.parse_args()
from keybord_control.ma52_scene import SCENE_WORLD,AUDITED_WORLD_SHA256,AUDITED_CHECKSUMS_SHA256
weights=R/'models/best.pt';digest=hashlib.sha256(weights.read_bytes()).hexdigest();assert digest=='e06a3c9ed4f9b9572dfb634a10160a9df6354708ae0dd350948f8e73c89dd97f'
optimized=R/'models/best_optimized.pt';optimized_digest=hashlib.sha256(optimized.read_bytes()).hexdigest();assert optimized_digest=='bab589d77e071c0ae12cc046b619849f9b6cd02db8c9e6d92566dba3ab5fa30d'
sdf=ET.parse(R/'current_others/runtime_project/drone.sdf').getroot();camera=sdf.find("model/link[@name='base_link']/sensor[@name='rgbcam']");assert camera is not None and [float(v)for v in camera.findtext('pose').split()]==[.2,0.,-.02,0.,0.,0.]
assert camera.findtext('camera/image/width')=='640' and camera.findtext('camera/image/height')=='480' and abs(float(camera.findtext('camera/horizontal_fov'))-1.2)<1e-9
assert SCENE_WORLD.is_file()and hashlib.sha256(SCENE_WORLD.read_bytes()).hexdigest()==AUDITED_WORLD_SHA256, 'Install the separately obtained MA52 scene via scripts/install_scene.py'
assert hashlib.sha256((SCENE_WORLD.parents[1]/'checksums.json').read_bytes()).hexdigest()==AUDITED_CHECKSUMS_SHA256
image_args=['--image',str(args.image.resolve())] if args.image else []
p=subprocess.run([str(R/'.venv-yolo/bin/python'),str(R/'scripts/verify_model.py'),*image_args],cwd=R,text=True,check=True)
print(json.dumps({'scene_sha256':AUDITED_WORLD_SHA256,'original_model_sha256':digest,'optimized_model_sha256':optimized_digest,'camera':'640x480 HFOV 1.2 body pitch 0'}))
