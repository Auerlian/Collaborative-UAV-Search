import json,subprocess,sys,tempfile,unittest
from pathlib import Path
import numpy as np
from PIL import Image
from target_mapping.geometry import camera_pose,project
ROOT=Path(__file__).resolve().parents[2]
class ManualCLI(unittest.TestCase):
 def test_metadata_baseline_and_no_overwrite(self):
  with tempfile.TemporaryDirectory() as td:
   d=Path(td);K=np.array([[467.742729187,0,320],[0,467.74269104,240],[0,0,1.]]);views=[];records=[];meta=d/'metadata.jsonl'
   for i,y in enumerate([0.,.5]):
    im=d/f'{i}.png';Image.new('RGB',(640,480)).save(im);c,r=camera_pose([0,y,1],[0,0,0,1]);st=1_000_000_000+i*100_000_000
    views.append({'image_path':str(im),'metadata_jsonl':str(meta),'pixel_xy':project([4,.2,.8],c,r,K).tolist()})
    records.append({'filename':im.name,'image_header_timestamp':{'ns':st},'pose_source':'gazebo_ground_truth','original_frame_id':'drone_0/camera_optical_frame','run_id':'synthetic','world_file_sha256':'45cf09705b165ffbd2c4fabf21e9ff70fa38fdd8aa28203aaa44fc94b1d74c5e','camera_configuration':{'pose_xyz_rpy':[.2,0,-.02,0,0,0],'width':640,'height':480,'horizontal_fov_rad':1.2},'pose_match':{'method':'exact_timestamp','time_error_seconds':0},'image_time_world_body_pose':{'position_m':dict(zip('xyz',[0,y,1])),'quaternion_xyzw':dict(zip('xyzw',[0,0,0,1]))}})
   meta.write_text(''.join(json.dumps(x)+'\n' for x in records));data={'pose_source':'SIM_POSE_DEBUG','track_id':'synthetic','observations':views};inp=d/'in.json';out=d/'out.json';inp.write_text(json.dumps(data))
   cmd=[sys.executable,str(ROOT/'target_mapping/manual_correspondence.py'),str(inp),'--output',str(out)]
   result=subprocess.run(cmd,capture_output=True,text=True);self.assertEqual(result.returncode,0,result.stderr);self.assertEqual(json.loads(out.read_text())['state'],'TENTATIVE')
   self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)
   records[1]['pose_match']['time_error_seconds']=.2;meta.write_text(''.join(json.dumps(x)+'\n' for x in records));self.assertNotEqual(subprocess.run(cmd[:-1]+[str(d/'out2.json')],capture_output=True).returncode,0)
if __name__=='__main__':unittest.main()
