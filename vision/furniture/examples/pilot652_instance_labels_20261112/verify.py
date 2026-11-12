"""Validate this fixed development annotation package; no third-party imports."""
from collections import Counter
import hashlib,json,math
from pathlib import Path
import struct

root=Path(__file__).resolve().parent
manifest=json.loads((root/'manifest.json').read_text(encoding='utf-8'))
for name,digest in manifest['sha256'].items():
    assert hashlib.sha256((root/name).read_bytes()).hexdigest()==digest, 'File differs from publication snapshot: '+name
registry={r['group_id']:r for r in json.loads((root/'instance_registry.json').read_text(encoding='utf-8'))['instances']}
classes=(root/'classes.txt').read_text(encoding='utf-8').splitlines()
count=0;entities=set();duplicates=[];empty=0;nonempty=0;out_of_bounds=[]
images=sorted((root/'images').glob('*.png'))
assert len(images)==105
for image in images:
    data=image.read_bytes();assert data[:8]==b'\x89PNG\r\n\x1a\n'
    width,height=struct.unpack('>II',data[16:24]);doc=json.loads(image.with_suffix('.json').read_text(encoding='utf-8'))
    assert (width,height)==(doc['imageWidth'],doc['imageHeight'])==(320,240)
    assert doc['imagePath']==image.name
    seen=Counter()
    empty+=not bool(doc['shapes']);nonempty+=bool(doc['shapes'])
    for sh in doc['shapes']:
        assert sh['shape_type']=='rectangle' and len(sh['points'])==2
        gid=sh['group_id'];assert type(gid) is int and gid in registry
        assert sh['label'] in classes and sh['label']==registry[gid]['label']
        (x0,y0),(x1,y1)=sh['points'];assert all(math.isfinite(n)for n in (x0,y0,x1,y1))
        assert abs(x1-x0)>0 and abs(y1-y0)>0
        if not(0<=min(x0,x1)<=max(x0,x1)<=width and 0<=min(y0,y1)<=max(y0,y1)<=height):out_of_bounds.append(image.name)
        seen[gid]+=1;entities.add(gid);count+=1
    duplicates.extend((image.name,gid)for gid,n in seen.items()if n>1)
assert (nonempty,empty,count,len(entities),len(duplicates))==(100,5,121,26,2)
print('PASS: 105 PNG/JSON pairs; 100 nonempty files; 121 shape IDs; 26 labeled instances.')
print('Known quality work: 2 duplicate groups; 5 empty files to review; background labels need completion.')
print('Box bounds warnings:',len(out_of_bounds),'(original coordinates retained).')
