"""Verify SIGINT exit with rclpy contexts, on isolated domain only."""
import os,signal,subprocess,sys,time,json,tempfile
from pathlib import Path
R=Path(__file__).resolve().parents[2];py=str(R/'.venv-yolo/bin/python');env=os.environ.copy();env['TARGET_MAPPING_ROS_DOMAIN_ID']='76';env['ROS_DOMAIN_ID']='76'
info='current_others/logs/runs/run_20261115T202722_025641Z_c1f069c1/drone_0/run_info.json';pose=str(Path(info).parent/'pose.jsonl');meta='target_mapping/runs/pilot_20261115/recorded_views/metadata.jsonl';obs='target_mapping/runs/pilot_20261115/target_observations.csv'
with tempfile.TemporaryDirectory(prefix='uav_shutdown_test_') as t:
 cases={'uav_3d':['-m','target_mapping.uav_3d'],'mapping':['-m','target_mapping.node','--mode','SIM_POSE_DEBUG','--run-dir',t+'/mapping'],'recorded_path':['-m','target_mapping.replay_3d_trajectory','--pose-log',pose,'--stats',t+'/stats.json','--frame-metadata',meta,'--frame-stamp-ns','576300000000'],'recorded_rays':['-m','target_mapping.replay_3d_bearings','--observations',obs,'--run-info',info,'--capture-metadata',meta,'--stamp-ns','576300000000']}
 procs={name:subprocess.Popen([py]+args,cwd=R,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True) for name,args in cases.items()};time.sleep(5)
 for p in procs.values():
  if p.poll() is None:p.send_signal(signal.SIGINT)
 result={}
 for name,p in procs.items():
  try:out,_=p.communicate(timeout=12)
  except subprocess.TimeoutExpired:p.kill();out,_=p.communicate();result[name]={'exit_code':p.returncode,'status':'TIMEOUT','tail':out[-800:]};continue
  result[name]={'exit_code':p.returncode,'status':'PASS' if p.returncode==0 else 'FAIL','tail':out[-800:]}
 output={'isolated_domain':76,'cases':result};(R/'target_mapping/evidence/shutdown_regression.json').write_text(json.dumps(output,ensure_ascii=False,indent=2)+'\n');print(json.dumps({k:v['status'] for k,v in result.items()}));sys.exit(0 if all(v['status']=='PASS' for v in result.values()) else 1)
