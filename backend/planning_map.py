"""One persisted polygon map for display and full-body route validation."""
import copy
import hashlib
import json
import math
import os
import time
import uuid
from pathlib import Path

from shapely.geometry import Polygon,Point,box,mapping,shape
from shapely.ops import unary_union
from shapely.prepared import prep
from shapely.validation import explain_validity


def polygons(geometry):
    if geometry.is_empty:
        return []
    if geometry.geom_type=='Polygon':
        return [geometry]
    return [part for part in geometry.geoms if part.geom_type=='Polygon' and not part.is_empty]


def feature(geometry,identifier,name):
    return dict(id=identifier,name=name,geometry=json.loads(json.dumps(mapping(geometry))))


def region(document):
    domain=box(*document['bounds'])
    occupied=unary_union([shape(item['geometry']) for item in document['obstacles']])
    return domain.difference(occupied)


def describe(document):
    result=copy.deepcopy(document)
    free=region(document)
    result['drivable']=mapping(free)
    result['free_area']=free.area
    result['obstacle_area']=box(*document['bounds']).area-free.area
    return result


class PlanningMapStore:
    def __init__(self,output):
        self.directory=Path(output)/'planning-maps'
        self.defaults={}

    def path(self,map_hash):
        if len(map_hash)!=64 or any(c not in '0123456789abcdef' for c in map_hash):
            raise ValueError('规划地图标识无效')
        return self.directory/(map_hash+'.json')

    def initialize(self,seed):
        key=seed['map_hash']
        self.path(key)
        if key not in self.defaults:
            domain=box(*seed['bounds'])
            surface=shape(seed['surface']).intersection(domain)
            # Simplify once before persistence; display and planning then share
            # exactly the same boundaries, including all interior rings.
            occupied=domain.difference(surface).simplify(.015,preserve_topology=True)
            parts=sorted(polygons(occupied),key=lambda part:part.area,reverse=True)
            obstacles=[feature(part,'map-boundary-'+str(index+1),'地图障碍 '+str(index+1)) for index,part in enumerate(parts)]
            self.defaults[key]=dict(version=1,map_name=seed['map_name'],map_hash=key,bounds=seed['bounds'],revision=0,updated_at=0.,obstacles=obstacles)
        path=self.path(key)
        document=json.loads(path.read_text()) if path.exists() else copy.deepcopy(self.defaults[key])
        self.validate(document,self.defaults[key])
        if not path.exists():
            self.write(document)
        return describe(document)

    def write(self,document):
        path=self.path(document['map_hash'])
        self.directory.mkdir(parents=True,exist_ok=True)
        temporary=path.with_name(path.name+'.'+uuid.uuid4().hex+'.tmp')
        try:
            with temporary.open('w') as stream:
                json.dump(document,stream,ensure_ascii=False,allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            temporary.replace(path)
        finally:
            if temporary.exists():
                temporary.unlink()

    def validate(self,document,base):
        if document.get('map_hash')!=base['map_hash'] or document.get('map_name')!=base['map_name'] or document.get('bounds')!=base['bounds']:
            raise ValueError('地图已切换，请重新载入障碍区域')
        items=document.get('obstacles')
        if not isinstance(items,list) or len(items)>256:
            raise ValueError('障碍区域必须为多边形列表，最多 256 个')
        domain=box(*base['bounds'])
        identifiers=set()
        vertices=0
        for item in items:
            identifier=item.get('id') if isinstance(item,dict) else None
            if not isinstance(identifier,str) or not identifier or len(identifier)>100 or identifier in identifiers:
                raise ValueError('障碍编号必须唯一且不能为空')
            identifiers.add(identifier)
            if not isinstance(item.get('name'),str) or not 0<len(item['name'])<=100:
                raise ValueError('障碍名称须为 1 至 100 个字符')
            geometry=item.get('geometry',{})
            if not isinstance(geometry,dict) or geometry.get('type')!='Polygon':
                raise ValueError(item['name']+' 必须是多边形')
            rings=geometry.get('coordinates')
            if not isinstance(rings,(list,tuple)) or not rings:
                raise ValueError(item['name']+' 缺少多边形边界')
            for ring in rings:
                if not isinstance(ring,(list,tuple)) or len(ring)<4 or ring[0]!=ring[-1]:
                    raise ValueError(item['name']+' 每条边界至少需要三个顶点并闭合')
                vertices+=len(ring)
                if vertices>50000:
                    raise ValueError('多边形顶点总数超过 50000')
                if any(not isinstance(p,(list,tuple)) or len(p)!=2 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in p) for p in ring):
                    raise ValueError(item['name']+' 含有无效坐标')
            polygon=shape(geometry)
            if not polygon.is_valid or polygon.is_empty or polygon.area<1e-6:
                raise ValueError(item['name']+' 边界无效，请检查自交或孔洞：'+explain_validity(polygon))
            if not domain.buffer(1e-7).covers(polygon):
                raise ValueError(item['name']+' 超出地图范围')
        if region(document).area<1e-6:
            raise ValueError('障碍覆盖了整张地图，请保留可行驶区域')

    def save(self,payload,current,reset=False):
        key=current['map_hash']
        path=self.path(key)
        live=json.loads(path.read_text()) if path.exists() else current
        if payload.get('map_hash')!=key or payload.get('revision')!=live['revision']:
            raise ValueError('障碍区域已被更新或地图已切换，请重新载入后编辑')
        result=copy.deepcopy(self.defaults[key] if reset else live)
        if not reset:
            result['obstacles']=copy.deepcopy(payload.get('obstacles'))
        result.pop('drivable',None)
        result.pop('free_area',None)
        result.pop('obstacle_area',None)
        self.validate(result,self.defaults[key])
        result.update(revision=live['revision']+1,updated_at=time.time())
        self.write(result)
        return describe(result)


def load_region(output,road_map):
    key=hashlib.sha256(road_map.to_opendrive().encode()).hexdigest()
    path=PlanningMapStore(output).path(key)
    if not path.exists():
        return None,0
    document=json.loads(path.read_text())
    if document.get('map_hash')!=key:
        raise ValueError('规划地图与当前 OpenDRIVE 不匹配')
    return region(document),document['revision']


def body_polygon(x,y,yaw,width,length,margin=0.):
    a=math.radians(yaw)
    forward=complex(math.cos(a),math.sin(a))
    center=complex(x,y)
    points=[center+forward*complex(dx,dy) for dx,dy in ((-length/2-margin,-width/2-margin),(length/2+margin,-width/2-margin),(length/2+margin,width/2+margin),(-length/2-margin,width/2+margin))]
    return Polygon([(p.real,p.imag) for p in points])


def validate_swept_region(rows,surface,width,length):
    """Check straight sweeps exactly and interpolate rotated bodies every 2 cm."""
    prepared=prep(surface)
    previous,previous_body=None,None
    for row in rows:
        body=body_polygon(row[0],row[1],row[2],width,length)
        if not prepared.covers(body):
            raise ValueError('轨迹整车扫掠进入障碍区域，请调整障碍边界或起终点')
        if previous is not None:
            delta=(row[2]-previous[2]+180.)%360.-180.
            if abs(delta)<1e-7:
                if not prepared.covers(previous_body.union(body).convex_hull):
                    raise ValueError('轨迹整车扫掠进入障碍区域，请调整障碍边界或起终点')
            else:
                steps=max(1,math.ceil(math.hypot(row[0]-previous[0],row[1]-previous[1])/.02),math.ceil(abs(delta)/.25))
                for index in range(1,steps):
                    t=index/steps
                    interpolated=body_polygon(previous[0]+t*(row[0]-previous[0]),previous[1]+t*(row[1]-previous[1]),previous[2]+t*delta,width,length)
                    if not prepared.covers(interpolated):
                        raise ValueError('轨迹整车扫掠进入障碍区域，请调整障碍边界或起终点')
        previous,previous_body=row,body
