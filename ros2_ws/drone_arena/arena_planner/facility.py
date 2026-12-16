"""R3 nominal structures: one editable source object, derived collision boxes.

Size order is local forward/left/up (depth/span/height), yaw is radians.
This mirrors the R3 facility_geometry box convention, not screen coordinates.
"""
import math
import numpy as np

def rotation(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s,0],[s,c,0],[0,0,1.]])

def boxes(o):
    if o['kind']!='structure':return [o]
    p=np.asarray(o['position'],float);depth,span,height=o['size'];out=[]
    def piece(suffix,left,z,width,h,thickness=depth,material=None):
        if width<=1e-9 or h<=1e-9:return
        c=p+rotation(o.get('yaw',0))@np.array([0,left,z])
        out.append(dict(id=o['id']+suffix,parent_id=o['id'],kind='no_fly',position=c.tolist(),
                        size=[thickness,width,h],yaw=o.get('yaw',0),clearance=o.get('clearance',0),
                        appearance=o.get('appearance','generic'),material=material or o.get('material','frame'),
                        display_color=o.get('display_color','#9db1be')))
    opening=o.get('opening')
    if opening:
        center=opening['offset'];width=opening['width'];bottom=opening['bottom'];top=bottom+opening['height']
        a,b=-span/2,center-width/2;c,e=center+width/2,span/2
        piece(':left',(a+b)/2,0,b-a,height)
        piece(':right',(c+e)/2,0,e-c,height)
        piece(':sill',center,(-height/2+bottom)/2,width,bottom+height/2)
        piece(':lintel',center,(top+height/2)/2,width,height/2-top)
    else:piece('',0,0,span,height)
    if o.get('surround'):
        n=o['surround'];side=(n['width']-span)/2
        # Surround spans from world floor z=0; preserve this source convention.
        for sign in (-1,1):piece(':net'+str(sign),sign*(span/2+side/2),n['height']/2-p[2],side,n['height'],n['thickness'],'net')
        top=p[2]+height/2;bottom=p[2]-height/2
        piece(':net_top',0,(top+n['height'])/2-p[2],span,n['height']-top,n['thickness'],'net')
        piece(':net_bottom',0,bottom/2-p[2],span,bottom,n['thickness'],'net')
    if o.get('sag',0)>0:piece(':sag',0,-o['sag']/2,span,o['sag'],depth,'net_uncertainty')
    return out

def corners(o):
    half=np.array(o['size'])/2
    local=np.array([[x,y,z] for z in (-half[2],half[2]) for x,y in [(-half[0],-half[1]),(half[0],-half[1]),(half[0],half[1]),(-half[0],half[1])]])
    return local@rotation(o.get('yaw',0)).T+o['position']

def opening_pose(o):
    a=o['opening'];p=np.asarray(o['position'])+rotation(o.get('yaw',0))@np.array([0,a['offset'],a['bottom']+a['height']/2])
    return p,rotation(o.get('yaw',0))[:,0]

def readiness(d):
    from .geometry import envelope,passage_envelope
    items=[]
    if d['limits'].get('clearance_mode')=='fixed':items.append(f"근접 배치: 기체 중심 이격 {envelope(d)*100:.0f}cm · 지도 오차 전체 미보장")
    if not d['sequence']:items.append('방문 순서 미설정 — 실제 마커·장애물·로버 경로를 입력하세요.')
    start=next(o for o in d['objects'] if o['kind']=='start')
    if not start.get('measured'):items.append('출발점·방향 미확인: 표시된 출발점은 편집 기준점입니다.')
    for o in d['objects']:
        if o.get('opening'):
            a=o['opening'];required=2*(passage_envelope(d,o)+o.get('clearance',0))
            if 'passage_radius' in o:items.append(f"{o.get('label',o['id'])}: 개구부 근접 통과 {o['passage_radius']*100:.0f}cm / 명목 형상 기준")
            items.append(f"{o.get('label',o['id'])}: 내부 {a['width']:.2f}×{a['height']:.2f} m / 필요 {required:.2f} m → "+('통과 불가 · 현장 상대 위치 보정 필요' if min(a['width'],a['height'])<=required else '크기 조건 충족 · 경로 충돌 검사는 별도'))
    if d.get('road_network'):items.append('R3 도로·건물: 사진 기반 명목 좌표 / 실제 로버 코스 미확정')
    return items
