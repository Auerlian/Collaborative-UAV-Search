#!/usr/bin/env python3
"""Publish MA52 structural visual boxes and original furniture collision geometries.

Gazebo source ground truth only. Human models are explicitly excluded. No SLAM,
no figure truth, no flight commands and no TF edge to another coordinate system.
"""
from __future__ import annotations
import argparse,collections,hashlib,json,os,shutil,sys,tempfile,time
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from keybord_control.common import apply_project_environment
apply_project_environment()
if 'TARGET_MAPPING_ROS_DOMAIN_ID' in os.environ:os.environ['ROS_DOMAIN_ID']=os.environ['TARGET_MAPPING_ROS_DOMAIN_ID']
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker,MarkerArray
from tf2_ros import StaticTransformBroadcaster

def pose(element):
 p=element.find('pose') if element is not None else None
 if p is None:return np.eye(4)
 if p.attrib:raise ValueError(f'unsupported pose attributes {p.attrib}')
 v=[float(x) for x in p.text.split()]
 if len(v)!=6:raise ValueError('only 6-component SDF poses supported')
 t=np.eye(4);t[:3,:3]=Rotation.from_euler('xyz',v[3:]).as_matrix();t[:3,3]=v[:3];return t

def numbers(s,n,default=None):
 if s is None:
  if default is not None:return default
  raise ValueError('missing vector')
 a=[float(x) for x in s.split()]
 if len(a)!=n or not np.isfinite(a).all() or any(x<=0 for x in a):raise ValueError('invalid size')
 return a

def marker_color(name,category,cfg):
 n=name.lower()
 if category=='floor':return [.54,.48,.38,float(cfg['floor_alpha'])]
 if category=='wall':return [.35,.66,.85,float(cfg['wall_alpha'])]
 if 'bed' in n:return [.95,.57,.28,float(cfg['furniture_alpha'])]
 if any(w in n for w in ('table','counter','desk')):return [.78,.58,.33,float(cfg['furniture_alpha'])]
 if any(w in n for w in ('sofa','chair')):return [.52,.72,.57,float(cfg['furniture_alpha'])]
 return [.72,.72,.74,float(cfg['furniture_alpha'])]


def ceiling_lamp_proxy_ids(cfg, records):
 """Identify the debug boxes by their verified SDF visual and collision, for RViz only."""
 world = ET.parse(ROOT / cfg['world_file'])
 lamp_uri = 'package://source/EnvGen/models/props/modern_ceiling_lamp_01/modern_ceiling_lamp_01.gltf'
 lamps = {model.attrib['name'] for model in world.findall('world/model')
          if any(uri.text == lamp_uri for uri in model.findall('link/visual/geometry/mesh/uri'))}
 return {r['id'] for r in records if r['name'] in lamps and r['category'] == 'prop'
         and r['representation'] == 'collision_geometry' and r['source_geometry'] == 'box'}

def build(cfg,asset_link):
 world=(ROOT/cfg['world_file']).resolve();digest=hashlib.sha256(world.read_bytes()).hexdigest()
 if digest!=cfg['world_sha256']:raise ValueError('world hash mismatch: re-audit before using simulation map')
 scene=world.parents[1];w=ET.parse(world).getroot().find('world');records=[];omitted=[]
 def add(geom,transform,name,category,source,approx):
  if geom is None or len(geom)!=1:omitted.append({'object':name,'source':source,'reason':'unsupported or missing geometry'});return
  g=geom[0];shape=g.tag;scale=None;mesh=None;mesh_source_uri=None
  if shape=='box':scale=numbers(g.findtext('size'),3)
  elif shape=='cylinder':
   radius=float(g.findtext('radius'));length=float(g.findtext('length'))
   if radius<=0 or length<=0:raise ValueError('invalid cylinder')
   scale=[2*radius,2*radius,length]
  elif shape=='sphere':
   radius=float(g.findtext('radius'));scale=[2*radius]*3
  elif shape=='mesh':
   uri=g.findtext('uri');scale=numbers(g.findtext('scale'),3,[1.,1.,1.])
   if not uri or not uri.startswith('package://assets/'):
    omitted.append({'object':name,'source':source,'reason':f'unsupported mesh URI {uri}'});return
   rel=Path(uri[len('package://assets/'):]);real=(scene/'assets'/rel).resolve()
   if not real.is_relative_to((scene/'assets').resolve()) or not real.is_file():raise FileNotFoundError(uri)
   mesh=(asset_link/rel).as_uri();mesh_source_uri=uri
  else:omitted.append({'object':name,'source':source,'reason':f'unsupported shape {shape}'});return
  q=Rotation.from_matrix(transform[:3,:3]).as_quat()
  records.append({'id':len(records),'name':name,'category':category,'source':source,'source_geometry':shape,'world_xyz_m':transform[:3,3].tolist(),'world_quaternion_xyzw':q.tolist(),'scale':scale,'mesh_source_uri':mesh_source_uri,'mesh_resource':mesh,'representation':approx,'visual_surface_error':'not quantified; source collision is an approximation to rendered furniture' if approx=='collision_geometry' else 'exact SDF visual primitive; no visual mesh approximation'})
 for model in w.findall('model'):
  name=model.get('name','')
  if name.startswith('human_'):continue
  if name=='ceiling':
   omitted.append({'object':name,'reason':'intentionally omitted to allow a view into rooms; actual roof plane remains in Gazebo'});continue
  if '_paint' in name or '_rug' in name or '_poster_' in name:
   omitted.append({'object':name,'reason':'decorative visual overlay omitted; structural geometry preserved'});continue
  base=pose(model)
  for link in model.findall('link'):
   lt=base@pose(link)
   isprop=any(v.find('geometry/mesh') is not None for v in link.findall('visual'))
   isfloor=name=='floor' or name.endswith('_floor')
   iswall=name.startswith('wall_') or name in ('south_wall','north_wall','west_wall','east_wall')
   if not (isprop or isfloor or iswall):
    omitted.append({'object':name,'reason':'non-structural inline model not included'});continue
   category='floor' if isfloor else 'wall' if iswall else 'prop'
   for g in link.findall('collision' if isprop else 'visual'):
    add(g.find('geometry'),lt@pose(g),name,category,f'{world.relative_to(ROOT)} model={name} link={link.get("name")} {g.tag}={g.get("name")}', 'collision_geometry' if isprop else 'sdf_visual_primitive')
 for include in w.findall('include'):
  name=include.findtext('name');uri=include.findtext('uri')
  if not uri or not uri.startswith('package://assets/'):omitted.append({'object':name,'reason':'unsupported include URI'});continue
  rel=Path(uri[len('package://assets/'):]);modelpath=(scene/'assets'/rel/'model.sdf').resolve()
  if not modelpath.is_relative_to((scene/'assets').resolve()) or not modelpath.is_file():raise FileNotFoundError(str(modelpath))
  model=ET.parse(modelpath).getroot().find('model');base=pose(include)
  # SDF include pose overrides the included model pose. All current asset model
  # roots have no explicit model pose; fail closed if this changes.
  if model.find('pose') is not None or model.findall('model'):raise ValueError(f'unsupported nested/model pose: {modelpath}')
  for link in model.findall('link'):
   lt=base@pose(link)
   for c in link.findall('collision'):
    add(c.find('geometry'),lt@pose(c),name,'furniture',f'{modelpath.relative_to(ROOT)} link={link.get("name")} collision={c.get("name")}', 'collision_geometry')
 return records,omitted

class Map3D(Node):
 def __init__(self,cfg,evidence):
  super().__init__('simulation_3d_map');self.cfg=cfg;self.tmp=tempfile.TemporaryDirectory(prefix='uav_3d_map_');self.assets=Path(self.tmp.name)/'assets';self.assets.symlink_to(ROOT/'Ma_EnvGen_52People_20261115/assets',target_is_directory=True)
  self.records,self.omitted=build(cfg,self.assets);self.anchor=StaticTransformBroadcaster(self);tr=TransformStamped();tr.header.frame_id=cfg['frame_id'];tr.child_frame_id='target_mapping/simulation_map_anchor';tr.transform.rotation.w=1.;tr.header.stamp=self.get_clock().now().to_msg();self.anchor.sendTransform(tr)
  qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE);self.pub=self.create_publisher(MarkerArray,cfg['map_topic'],qos);self.array=MarkerArray()
  hidden = set() if cfg.get('show_ceiling_lamp_collision_boxes', False) else ceiling_lamp_proxy_ids(cfg, self.records)
  for r in self.records:
   m=Marker();m.header.frame_id=cfg['frame_id'];m.ns='SIMULATION_3D_MAP';m.id=r['id'];m.action=Marker.ADD;m.type={'box':Marker.CUBE,'cylinder':Marker.CYLINDER,'sphere':Marker.SPHERE,'mesh':Marker.MESH_RESOURCE}[r['source_geometry']]
   if m.id in hidden:
    # Remove a previously latched proxy when an existing RViz display reconnects.
    m.action=Marker.DELETE;self.array.markers.append(m);continue
   m.pose.position.x,m.pose.position.y,m.pose.position.z=r['world_xyz_m'];m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=r['world_quaternion_xyzw'];m.scale.x,m.scale.y,m.scale.z=r['scale'];m.color.r,m.color.g,m.color.b,m.color.a=marker_color(r['name'],r['category'],cfg)
   if r['mesh_resource']:m.mesh_resource=r['mesh_resource'];m.mesh_use_embedded_materials=False
   self.array.markers.append(m)
  label=Marker();label.header.frame_id=cfg['frame_id'];label.ns='SIMULATION_3D_MAP_LABEL';label.id=0;label.type=Marker.TEXT_VIEW_FACING;label.action=Marker.ADD;label.pose.position.x=-9.;label.pose.position.y=-7.;label.pose.position.z=3.2;label.pose.orientation.w=1.;label.scale.z=.32;label.color.r=1.;label.color.g=.8;label.color.a=1.;label.text='SIMULATION 3D MAP | Gazebo ground truth | NOT SLAM';self.array.markers.append(label)
  evidence.mkdir(parents=True,exist_ok=True);summary={'world':str(ROOT/cfg['world_file']),'world_sha256':cfg['world_sha256'],'frame':cfg['frame_id'],'source':'Gazebo SDF simulation reference; not SLAM','counts_by_category':dict(collections.Counter(r['category'] for r in self.records)),'counts_by_shape':dict(collections.Counter(r['source_geometry'] for r in self.records)),'total_geometries':len(self.records),'included_furniture_instances':len({r['name'] for r in self.records if r['category']=='furniture'}),'approximations':sum(r['representation']=='collision_geometry' for r in self.records),'omitted':self.omitted,'records':self.records}
  summary.update(displayed_geometries=len(self.records)-len(hidden),hidden_ceiling_lamp_collision_ids=sorted(hidden))
  (evidence/'geometry_manifest.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n');self.timer=self.create_timer(2.,self.publish);self.publish();self.get_logger().info('SIMULATION 3D MAP: '+json.dumps({k:v for k,v in summary.items() if k not in ('records','omitted')}))
 def publish(self):
  stamp=self.get_clock().now().to_msg()
  for m in self.array.markers:m.header.stamp=stamp
  self.pub.publish(self.array)
 def close(self):self.tmp.cleanup()

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--config',type=Path,default=ROOT/'target_mapping/config/3d_map_config.yaml');ap.add_argument('--evidence',type=Path,default=ROOT/'target_mapping/evidence');a=ap.parse_args();cfg=yaml.safe_load(a.config.read_text());rclpy.init();node=None
 try:node=Map3D(cfg,a.evidence);rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:
  if node:node.close();node.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
