"""Verify this self-contained LabelMe supplementary dataset. Python standard library only."""
import hashlib,json,math,struct
from pathlib import Path
root=Path(__file__).resolve().parent
manifest=json.loads((root/'manifest.json').read_text(encoding='utf-8'))
for name,digest in manifest['sha256'].items():
    p=root/name
    assert p.is_file() and hashlib.sha256(p.read_bytes()).hexdigest()==digest,name
registry={r['group_id']:r for r in json.loads((root/'instance_registry.json').read_text(encoding='utf-8'))['instances']}
summary=json.loads((root/'summary.json').read_text(encoding='utf-8'))
boxes=0;ids=set();reviewed=0
for name in summary['selected_images']:
    image=root/'images'/name;data=image.read_bytes()
    assert data[:8]==b'\x89PNG\r\n\x1a\n'
    width,height=struct.unpack('>II',data[16:24])
    doc=json.loads(image.with_suffix('.json').read_text(encoding='utf-8'))
    assert (width,height)==(doc['imageWidth'],doc['imageHeight'])
    assert doc['imagePath']==name and doc['imageData'] is None
    assert set(doc['flags'])=={'human_reviewed'} and type(doc['flags']['human_reviewed'])is bool
    reviewed+=doc['flags']['human_reviewed']
    for sh in doc['shapes']:
        gid=sh['group_id'];assert type(gid)is int and gid in registry and registry[gid]['label']==sh['label']
        assert sh['shape_type']=='rectangle' and len(sh['points'])==2
        (x0,y0),(x1,y1)=sh['points']
        assert all(type(v)in(int,float) and math.isfinite(v)for v in(x0,y0,x1,y1))
        assert 0<=min(x0,x1)<max(x0,x1)<=width and 0<=min(y0,y1)<max(y0,y1)<=height
        boxes+=1;ids.add(gid)
assert len(summary['selected_images'])==41
assert boxes==summary['box_count'] and reviewed==summary['human_reviewed_image_count']
assert ids==set(summary['annotated_group_ids'])
assert set(summary['primary_group_ids'])<=ids
print('DATASET VERIFY PASS:',41,'images;',boxes,'boxes;',len(ids),'instances;',reviewed,'human-reviewed images')
