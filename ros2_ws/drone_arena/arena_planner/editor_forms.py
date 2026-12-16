"""Human-facing forms. Angles in degrees; persisted values remain radians."""
import copy
import math
from pathlib import Path
import numpy as np
from .qt_compat import C, G, W, Signal, spin, button, event_pos
from .model import basis, validate, calibrate, PlanningError

LABELS = {'start':'출발 위치', 'marker':'마커', 'ring':'링', 'pillar':'기둥',
          'wall':'벽', 'gate':'사각 링', 'rover':'로버', 'no_fly':'건물 / 금지 구역', 'waypoint':'경유점', 'road':'도로','structure':'구조물'}
COLORS = {'start':'#16956b','marker':'#dc8a12','ring':'#1684bf','pillar':'#64748b',
          'wall':'#64748b','gate':'#8a55cc','rover':'#d54a88','no_fly':'#dc5662','waypoint':'#228b9f','road':'#3b4654','structure':'#91a9b1'}

APPEARANCES={'generic':'일반 장애물','building':'건물','house':'주택','tree':'나무 모형','curb':'낮은 턱'}
SCENE_COLORS={'building':'#779ebd','house':'#bb876f','tree':'#548a58','curb':'#c7a574'}
def object_label(o):
    return o.get('label') or APPEARANCES.get(o.get('appearance'),LABELS[o['kind']])


def default_object(kind, x, y):
    o=dict(id=kind,kind=kind,position=[x,y,1.2],yaw=0.,measured=False,clearance=0.)
    if kind in ('ring','gate','marker'): o['normal']=[0,1,0]
    if kind=='marker': o.update(marker_id=None,code_size=.16,print_size=.2,standoff=1.)
    if kind=='ring': o.update(inner_diameter=2.,outer_diameter=2.3,thickness=.08,approach=1.)
    if kind=='gate': o.update(width=.5,height=.5,frame=.035,thickness=.05,approach=.35,mission='M2',marker_id=None,marker_offset_local=[0.,0.,.38],marker_code_width_m=.21,marker_code_height_m=.20)
    if kind in ('ring','pillar','wall'):o['marker_id']=None
    if kind=='pillar': o.update(radius=.2,height=2.);o['position'][2]=0
    if kind=='wall': o.update(end=[x+1,y],height=3.,thickness=.1);o['position'][2]=0
    if kind=='no_fly': o.update(size=[.5,.5,1.])
    if kind=='road': o.update(size=[.9,2.,.01]);o['position'][2]=0
    if kind=='structure':o.update(size=[.5,.5,1.],structure_type='massing',layer='city',material='city');o['position'][2]=.5
    if kind=='rover':
        o['position'][2]=0
        o.update(size=[.322,.220,.251],route=[[x,y],[x,y+1]],speeds=[.2],dwell=[0.,0.],pattern='once',
                 start_time=0.,start_time_known=False,handoff_time=120.,marker_id=None,marker_code_width_m=.21,marker_code_height_m=.20,marker_offset=[0,0,.85],marker_yaw=math.pi,
                 pad_offset=[0,0,.251],standoff=1.1)
    return o


def friendly_error(error):
    raw=str(error)
    translations=[
        ('rover route outside roads','로버 경로가 도로 밖으로 나갑니다. 차체 폭까지 도로 안에 들어오도록 경로 또는 도로 크기를 수정하세요.'),
        ('rover route blocked','로버 경로가 건물·모형과 겹칩니다. 표시된 장애물을 피해 경로를 다시 그려 주세요.'),
        ('aperture','문 또는 링이 너무 좁습니다. 내부 크기·기체 크기·지도 오차를 확인하세요. 안전 여유를 포함하면 통과할 수 없습니다.'),
        ('deadline','로버에 접근할 시간이 부족합니다. 로버 속성의 「추적 전환 시각」을 더 늦게 설정하세요.'),
        ('outside bounds','객체가 경기장 밖에 있습니다. 위치를 경기장 안으로 옮겨 주세요.'),
        ('boundary / altitude','경기장 가장자리 또는 높이 제한에 너무 가깝습니다. 출발점·목표점을 안쪽으로 옮기세요.'),
        ('Empty mission','방문할 목표가 없습니다. 마커·링·경유점을 하나 배치하거나 「방문 순서」에 추가하세요.'),
        ('No collision-free','장애물을 피해 갈 공간을 찾지 못했습니다. 배치와 크기를 확인하세요.'),
        ('blocked by','출발점·목표점 또는 통과 구간이 장애물과 겹칩니다. 표시된 객체의 위치와 크기를 확인하세요.'),
        ('dynamic collision','예상 시각에 드론과 로버가 너무 가까워집니다. 로버 경로나 추적 전환 시각을 조정하세요.'),
        ('mast clearance','드론이 로버의 마커 지지대와 너무 가까워집니다. 관측 거리를 늘리거나 경로를 조정하세요.'),
        ('Mission order','방문 순서는 M1 → M2 → M3 순서여야 합니다. 같은 미션 안에서 순서를 바꾸세요.'),
        ('position must match first route point','로버의 위치와 경로 출발점이 다릅니다. 로버 경로를 다시 그리거나 경로 표의 첫 점을 확인해 주세요.'),
        ('Rover handoff','로버는 방문 순서의 마지막에 배치해야 합니다.'),
        ('ring outer','링 외경은 내경보다 커야 합니다.'),
        ('attached marker ID','부착 마커 ID는 0~49의 정수여야 합니다.'),
        ('code > print','마커 코드 크기는 인쇄물 크기보다 작거나 같아야 합니다.'),
        ('loop must','반복 경로의 마지막 점을 첫 번째 점과 같은 위치로 지정하세요.'),
        ('zero wall','벽의 시작점과 끝점은 서로 달라야 합니다.'),
        ('tilted marker','마커는 수직으로 세워 주세요. 기울어진 마커의 카메라 관측 계산은 아직 지원하지 않습니다.'),
        ('camera range/FOV','마커가 설정한 카메라 관측 범위 밖입니다. 관측 거리 또는 카메라 설정을 확인하세요.'),
        ('line of sight','마커와 관측 위치 사이를 장애물이 가리고 있습니다. 마커 방향이나 배치를 바꾸세요.'),
        ('Duplicate/empty','이름이 비어 있거나 중복됩니다. 다른 이름을 입력하세요.'),
    ]
    for key,message in translations:
        if key in raw: return message
    return '입력값을 확인해 주세요. 위치·크기·방문 순서가 올바른지 확인한 후 다시 시도하세요.'


class PropertyPanel(W.QWidget):
    applied = Signal(object)
    route_requested = Signal()

    def __init__(self):
        super().__init__()
        self.obj=None;self.fields={};self.original={};self.dirty=False
        outer=W.QVBoxLayout(self);outer.setContentsMargins(0,0,0,0)
        self.title=W.QLabel('객체를 선택하세요');self.title.setStyleSheet('font-size:17px;font-weight:600;')
        outer.addWidget(self.title)
        self.hint=W.QLabel('지도에서 객체를 누르면 위치와 크기를 바꿀 수 있습니다.');self.hint.setWordWrap(True);self.hint.setObjectName('muted');outer.addWidget(self.hint)
        self.scroll=W.QScrollArea();self.scroll.setWidgetResizable(True);outer.addWidget(self.scroll,1)
        self.note=W.QLabel();self.note.setWordWrap(True);outer.addWidget(self.note)
        self.apply_button=button('변경 적용',lambda:self.applied.emit(None),True);outer.addWidget(self.apply_button)
        self.show_object(None)

    def show_object(self,obj):
        self.obj=copy.deepcopy(obj);self.fields={};self.original={};self.dirty=False;self.route_dirty=False
        content=W.QWidget();content.setObjectName('property_content');content.setStyleSheet('#property_content { background:white; }');self.form=W.QFormLayout(content);self.form.setFieldGrowthPolicy(W.QFormLayout.AllNonFixedFieldsGrow)
        self.form.setContentsMargins(10,10,10,10);self.form.setSpacing(8);self.form.setRowWrapPolicy(W.QFormLayout.WrapLongRows);self.scroll.setWidget(content)
        self.apply_button.setEnabled(False);self.note.setText('')
        if obj is None:
            self.title.setText('객체 속성');self.form.addRow(W.QLabel('왼쪽에서 도구를 고르고\n지도에 클릭해 보세요.'));return
        kind=obj['kind'];self.title.setText(f"{object_label(obj)} · {obj['id']}")
        self.hint.setText('숫자를 바꾼 뒤 「변경 적용」을 누르세요.\n위치는 지도에서 끌어서 옮겨도 됩니다.')
        name=W.QLineEdit(obj['id']);self.add_field('id','지도상의 이름',name)
        if kind in ('no_fly','pillar'):
            style=W.QComboBox()
            for key,label in APPEARANCES.items():style.addItem(label,key)
            style.setCurrentIndex(style.findData(obj.get('appearance','generic')));self.add_field('appearance','모형 표시',style)
        if obj.get('source_note'):
            note=W.QLabel(obj['source_note']);note.setWordWrap(True);self.form.addRow(note)
        for i,label in enumerate(('폭 방향 X','길이 방향 Y','높이 Z')):
            self.add_number(f'position.{i}',label,obj['position'][i])
        if kind=='start':
            enabled=W.QCheckBox('수직 이륙을 경로에 포함');enabled.setChecked('takeoff_altitude' in obj);self.add_field('takeoff_enabled','이륙',enabled)
            self.add_number('takeoff_altitude','이륙 완료 높이',obj.get('takeoff_altitude',max(1.,obj['position'][2]+.1)),minimum=.01)
            hint=W.QLabel('Z는 이륙 전 기체 중심 높이입니다.\n기체 반경 이상으로 입력하세요. 이륙 후 목표로 이동합니다.');hint.setWordWrap(True);self.form.addRow(hint)
        if kind=='gate':
            transition=W.QCheckBox('M1 마지막 개구부로 사용')
            transition.setChecked(obj.get('mission_transition')=='M1_M2')
            self.add_field('m1_exit','M1 → M2 연결',transition)
        if kind=='ring' or obj.get('opening'):
            enabled=W.QCheckBox('이 개구부에만 별도 반경 적용');enabled.setChecked('passage_radius' in obj);self.add_field('passage_override','개구부 근접 통과',enabled)
            self.add_number('passage_radius','통과 시 중심 이격',obj.get('passage_radius',.2),minimum=.01)
            hint=W.QLabel('예: 50cm 개구부 → 반경 20cm.\n개구부 내부 통로에만 적용하며 주변 장애물 검사는 유지합니다. 지도 오차 전체는 미보장입니다.');hint.setWordWrap(True);self.form.addRow(hint)
        if kind in ('start','marker','ring','gate','waypoint','rover','structure','no_fly'):
            n=basis(obj)[0] if 'normal' in obj else None
            yaw=math.atan2(n[1],n[0]) if n is not None else obj.get('yaw',0)
            self.add_number('yaw_deg','방향',math.degrees(yaw)%360,' °',-360,360,1,5)
            choices=W.QWidget();row=W.QHBoxLayout(choices);row.setContentsMargins(0,0,0,0);row.setSpacing(3)
            for angle in (0,90,180,270):
                preset=button(f'{angle}°',lambda _,a=angle:self.fields['yaw_deg'].setValue(a));preset.setFixedWidth(37);preset.setStyleSheet('padding:5px 1px;');row.addWidget(preset)
            self.form.addRow('',choices)
            text='0° = 폭 +X(아래) · 90° = 길이 +Y(오른쪽)'
            if kind=='marker':text+='\n화살표는 마커가 바라보는 쪽입니다.'
            elif kind in ('ring','gate'):text+='\n화살표 방향으로 드론이 통과합니다.'
            help_label=W.QLabel(text);help_label.setWordWrap(True);help_label.setObjectName('muted');self.form.addRow(help_label)
            if n is not None and kind in ('ring','gate'):
                self.add_number('tilt_deg','통과 방향의 상하 각도',math.degrees(math.asin(float(np.clip(n[2],-1,1)))),' °',-90,90,1,5)
        if kind in ('marker','gate','rover','ring','pillar','wall','structure'):
            optional=kind in ('ring','pillar','wall','structure')
            if optional:
                attached=W.QCheckBox('부착되어 있음');attached.setChecked('marker_id' in obj)
                self.add_field('marker_attached','부착 마커',attached)
            known=W.QCheckBox('ID 확인 완료');known.setChecked(obj.get('marker_id') is not None)
            self.add_field('marker_id_known','ID 확인 여부',known)
            mid=W.QSpinBox();mid.setRange(0,49);mid.setValue(obj.get('marker_id') or 0)
            self.add_field('marker_id','실제 ArUco ID',mid)
            def enabled(*args):
                is_attached=not optional or attached.isChecked()
                known.setEnabled(is_attached);active=is_attached and known.isChecked();mid.setEnabled(active)
                mid.blockSignals(True)
                if active:
                    mid.setSpecialValueText('');mid.setMinimum(0)
                else:
                    mid.setMinimum(-1);mid.setSpecialValueText('미정');mid.setValue(-1)
                mid.blockSignals(False)
            known.toggled.connect(enabled)
            if optional:attached.toggled.connect(enabled)
            enabled()
            hint=W.QLabel('이름·방문 순번과 ID는 서로 다릅니다.\nID를 모르면 확인 체크를 끄세요 → 미정.\nDICT_4X4_50 · 실제 ID 0~49')
            hint.setWordWrap(True);hint.setObjectName('muted');self.form.addRow(hint)
        if kind=='gate':
            relation=W.QComboBox()
            relation.addItem('마커가 링 위 → 마커 아래로 통과',1)
            relation.addItem('마커가 링 아래 → 마커 위로 통과',-1)
            offset=obj.get('marker_offset_local',[0.,0.,.38])
            relation.setCurrentIndex(0 if offset[2]>=0 else 1)
            self.add_field('marker_side','마커와 링 위치',relation)
            self.add_number('marker_center_offset_m','링 중심 ↔ 마커 중심 거리',abs(offset[2]),minimum=.001)
            for key,label,default in [('marker_code_width_m','마커 실제 가로',.21),('marker_code_height_m','마커 실제 세로',.20)]:
                self.add_number(key,label,obj.get(key,default),minimum=.001)
        names={'inner_diameter' :'링 내경','outer_diameter':'링 외경','width':'통과 폭','height':'높이',
               'radius':'반지름','thickness':'두께','frame':'문틀 두께','approach':'진입 거리','exit_m':'통과 후 거리',
               'code_size':'마커 코드 한 변','print_size':'인쇄물 한 변','standoff':'관측 거리'}
        for key,label in names.items():
            if key in obj:self.add_number(key,label,obj[key],minimum=.001,maximum=100)
        if kind=='wall':
            for i,label in enumerate(('벽 끝 X','벽 끝 Y')):self.add_number(f'end.{i}',label,obj['end'][i])
        if kind in ('rover','no_fly','road','structure'):
            for i,label in enumerate(('크기 X','크기 Y','크기 Z')):self.add_number(f'size.{i}',label,obj['size'][i],minimum=.001)
        if kind=='structure':
            note=W.QLabel('크기 X/Y는 회전 전 로컬 축 기준입니다.\nZ는 구조물 중심 높이입니다.');note.setWordWrap(True);self.form.addRow(note)
            if 'sag' in obj:self.add_number('sag','천장망 처짐',obj['sag'],minimum=0)
            if obj.get('opening'):
                for key,label in [('offset','개구부 좌우 오프셋'),('width','개구부 내부 폭'),('height','개구부 내부 높이')]:self.add_number('opening.'+key,label,obj['opening'][key],minimum=-100 if key=='offset' else .01)
                self.add_number('opening_bottom_world','바닥→개구부 하단',obj['position'][2]+obj['opening']['bottom'],minimum=0)
                from .mission_rules import is_m1_exit
                if is_m1_exit(obj):
                    self.fields['opening.width'].setEnabled(False)
                    self.form.addRow(W.QLabel('M1→M2 개구부: 폭 50 cm · 높이는 실측값 입력\nM1 마지막 목표로 자동 연결됩니다.'))
            if obj.get('surround'):
                for key,label in [('width','주변망 전체 폭'),('height','주변망 전체 높이'),('thickness','주변망 두께')]:self.add_number('surround.'+key,label,obj['surround'][key],minimum=.001)
        if kind=='rover':
            known_start=W.QCheckBox('출발 시각을 알고 있음');known_start.setChecked(obj.get('start_time_known',False));self.add_field('start_time_known','출발 시각',known_start)
            label=W.QLabel('M3는 위의 실제 ArUco ID로 로버를 추적합니다.\n출발 시각 미상이면 마커 관측으로 직선 주행을 판단합니다.');label.setWordWrap(True);self.form.addRow(label)
            self.add_number('marker_code_width_m','마커 코드 폭',obj.get('marker_code_width_m',.21),minimum=.01)
            self.add_number('marker_code_height_m','마커 코드 높이',obj.get('marker_code_height_m',.20),minimum=.01)
            for key,label in [('start_time','로버 출발 시각'),('handoff_time','추적 전환 시각')]:
                self.add_number(key,label,obj[key],' 초',0,100000,2,.5)
            pattern=W.QComboBox()
            for label,key in [('한 번 이동 후 정지','once'),('왕복 이동','pingpong'),('닫힌 경로 반복','loop')]:pattern.addItem(label,key)
            pattern.setCurrentIndex(pattern.findData(obj['pattern']));self.add_field('pattern','이동 방식',pattern)
            self.add_number('marker_yaw_deg','로버 기준 마커 방향',math.degrees(obj.get('marker_yaw',0)),' °',-360,360,1,5)
            for key,label in [('marker_offset','마커'),('pad_offset','착륙 패드')]:
                for i,axis in enumerate(('X','Y','높이')):
                    if i!=2:self.add_number(f'{key}.{i}',f'{label} 오프셋 {axis}',obj[key][i])
            self.add_number('marker_height_world','지면 기준 마커 중심 높이',obj['position'][2]+obj['marker_offset'][2],minimum=.01)
            self.add_number('pad_height_world','지면 기준 패드 높이',obj['position'][2]+obj['pad_offset'][2],minimum=.01)
            self.form.addRow(button('지도에서 로버 경로 다시 그리기',self.route_requested.emit))
            self.form.addRow(W.QLabel('경로 점별 속도와 정지 시간'))
            self.route_table=W.QTableWidget(len(obj['route']),4);self.route_table.setHorizontalHeaderLabels(['X (m)','Y (m)','다음 속도','정지 (초)'])
            self.route_table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch);self.route_table.setMinimumHeight(160)
            for row,p in enumerate(obj['route']):
                for col,value in enumerate([*p,obj['speeds'][row] if row<len(obj['speeds']) else None,obj['dwell'][row]]):
                    item=W.QTableWidgetItem('—' if value is None else f'{value:g}')
                    if value is None:item.setFlags(item.flags() & ~C.Qt.ItemIsEditable)
                    self.route_table.setItem(row,col,item)
            self.route_table.itemChanged.connect(self.route_changed);self.form.addRow(self.route_table)
            label=W.QLabel('다음 속도: 이 점에서 다음 점까지의 m/s.\n정지 시간: 해당 점에 머무는 초.');label.setWordWrap(True);label.setObjectName('muted');self.form.addRow(label)
        self.add_number('clearance','이 객체의 추가 안전 여유',obj.get('clearance',0),minimum=0)
        measured=W.QCheckBox('직접 측정한 위치·크기입니다');measured.setChecked(obj.get('measured',False));self.add_field('measured','실측 여부',measured)

    def add_field(self,key,label,widget):
        self.fields[key]=widget;self.original[key]=self.value(widget)
        caption=W.QLabel(label);caption.setWordWrap(True);caption.setFixedWidth(100);self.form.addRow(caption,widget)
        signal=(widget.textEdited if isinstance(widget,W.QLineEdit) else widget.toggled if isinstance(widget,W.QCheckBox)
                else widget.currentIndexChanged if isinstance(widget,W.QComboBox) else widget.valueChanged)
        signal.connect(self.mark_dirty)

    def add_number(self,key,label,value,suffix=' m',minimum=-1000,maximum=1000,decimals=3,step=.1):
        self.add_field(key,label,spin(value,suffix,minimum,maximum,decimals,step))

    def route_changed(self,*args):
        self.route_dirty=True;self.mark_dirty()

    def mark_dirty(self,*args):
        self.dirty=True;self.apply_button.setEnabled(True);self.note.setText('아직 적용하지 않은 변경이 있습니다.');self.note.setStyleSheet('color:#b56b12;')

    @staticmethod
    def value(widget):
        if isinstance(widget,W.QLineEdit):return widget.text().strip()
        if isinstance(widget,W.QCheckBox):return widget.isChecked()
        if isinstance(widget,W.QComboBox):return widget.currentData()
        return widget.value()

    def read(self):
        if self.obj is None:return None
        o=copy.deepcopy(self.obj);changes={k:self.value(w) for k,w in self.fields.items() if self.value(w)!=self.original[k]}
        for key,value in changes.items():
            if key.endswith('_deg') or key in ('marker_attached','marker_id_known','marker_id','opening_bottom_world','takeoff_enabled','takeoff_altitude','passage_override','passage_radius','marker_height_world','pad_height_world'):continue
            if '.' in key:
                parent,index=key.split('.');o[parent][int(index) if index.isdigit() else index]=value
            else:o[key]=value
        if 'opening_bottom_world' in changes:o['opening']['bottom']=changes['opening_bottom_world']-o['position'][2]
        for enabled,key in [('takeoff_enabled','takeoff_altitude'),('passage_override','passage_radius')]:
            if enabled in self.fields:
                if self.fields[enabled].isChecked():
                    if key not in o or self.fields[key].value()!=self.original[key]:o[key]=self.fields[key].value()
                else:o.pop(key,None)
        if o['kind'] in ('marker','gate','rover','ring','pillar','wall','structure'):
            attached=o['kind'] in ('marker','gate','rover') or self.fields['marker_attached'].isChecked()
            if attached:o['marker_id']=self.fields['marker_id'].value() if self.fields['marker_id_known'].isChecked() else None
            else:o.pop('marker_id',None)
        if o['kind']=='gate':
            if self.fields['m1_exit'].isChecked():
                o['mission_transition']='M1_M2';o['width']=.5
                if self.obj.get('mission_transition')!='M1_M2':o['approach']=max(1.,o['approach']);o['exit_m']=.25
            else:o.pop('mission_transition',None)
            o.pop('m1_exit',None)
            side=self.fields['marker_side'].currentData()
            distance=self.fields['marker_center_offset_m'].value()
            o['marker_offset_local']=[0.,0.,float(side)*distance]
            o.pop('marker_side',None);o.pop('marker_center_offset_m',None)
        delta=np.asarray(o['position'])-self.obj['position']
        if o['kind']=='wall':
            for i in range(2):
                if f'end.{i}' not in changes:o['end'][i]+=float(delta[i])
        if 'yaw_deg' in changes or 'tilt_deg' in changes:
            yaw=math.radians(self.value(self.fields['yaw_deg']));o['yaw']=yaw
            if 'normal' in o:
                pitch=math.radians(self.value(self.fields['tilt_deg'])) if 'tilt_deg' in self.fields else math.asin(float(basis(o)[0][2]))
                o['normal']=[math.cos(pitch)*math.cos(yaw),math.cos(pitch)*math.sin(yaw),math.sin(pitch)]
        if 'marker_yaw_deg' in changes:o['marker_yaw']=math.radians(changes['marker_yaw_deg'])
        if o['kind']=='rover':
            o['marker_offset'][2]=self.fields['marker_height_world'].value()-o['position'][2]
            o['pad_offset'][2]=self.fields['pad_height_world'].value()-o['position'][2]
            if not self.route_dirty:
                o['route']=(np.asarray(o['route'])+delta[:2]).tolist()
                return o
            route=[];speeds=[];dwell=[]
            for row in range(self.route_table.rowCount()):
                values=[float(self.route_table.item(row,c).text()) for c in (0,1,3)]
                route.append(values[:2]);dwell.append(values[2])
                if row<self.route_table.rowCount()-1:speeds.append(float(self.route_table.item(row,2).text()))
            if not np.allclose(route,self.obj['route']):o['position'][:2]=route[0]
            else:route=(np.asarray(route)+delta[:2]).tolist()
            o.update(route=route,speeds=speeds,dwell=dwell)
        return o


class SettingsDialog(W.QDialog):
    """Typed project settings, including all user-facing angular fields in degrees."""
    def __init__(self,data,parent=None):
        super().__init__(parent);self.data=copy.deepcopy(data);self.setWindowTitle('경기장과 비행 설정');self.resize(620,620)
        outer=W.QVBoxLayout(self);tabs=W.QTabWidget();outer.addWidget(tabs);self.fields={};self.baseline={}
        def page(title):
            scroll=W.QScrollArea();scroll.setWidgetResizable(True);w=W.QWidget();form=W.QFormLayout(w);scroll.setWidget(w);tabs.addTab(scroll,title);return form
        def number(form,key,label,value,suffix=' m',low=0,high=1000):
            w=spin(value,suffix,low,high);self.fields[key]=w;self.baseline[key]=w.value();form.addRow(label,w)
        arena=page('경기장 · 안전')
        for i,name in enumerate(('X','Y','Z')):
            number(arena,f'lo.{i}',f'{name} 최소',data['bounds'][0][i],low=-1000)
            number(arena,f'hi.{i}',f'{name} 최대',data['bounds'][1][i],low=-1000)
        for key,label in [('map_error','지도 위치 오차 ±'),('body_radius','기체를 감싸는 반경'),('margin','추가 안전 여유')]:number(arena,key,label,data['limits'][key])
        self.clearance_mode=W.QComboBox();self.clearance_mode.addItem('근접 배치 · 지정한 중심 이격거리','fixed');self.clearance_mode.addItem('보수적 · 지도 오차 전체 포함','uncertainty')
        self.clearance_mode.setCurrentIndex(self.clearance_mode.findData(data['limits'].get('clearance_mode','uncertainty')));arena.addRow('충돌 이격 기준',self.clearance_mode)
        number(arena,'clearance_radius','기체 중심 최소 이격',data['limits'].get('clearance_radius',.3),low=.01)
        from .geometry import envelope
        number(arena,'boundary_margin_xy_m','외곽 XY 경계 이격 (0: 경계 허용)',data['limits'].get('boundary_margin_xy_m',envelope(data)))
        note=W.QLabel('외곽 XY 경계 이격 0이면 경계선 위의 목표점도 허용합니다.\n미션 구역선은 배치·통과를 막지 않습니다. 실제 벽·건물 형상은 경로에 반영합니다.');note.setWordWrap(True);arena.addRow(note)
        note=W.QLabel('지도 오차 기본값은 각 축 ±0.30m입니다.\n보수적 모드에서 기체 크기와 오차 전체를 합산합니다.');note.setWordWrap(True);arena.addRow(note)
        motion=page('이동 · 회전')
        for key,label,suffix,low,high in [('speed','최대 속도',' m/s',.01,10),('acceleration','최대 가속도',' m/s²',.01,10),('dt','파일 표본 간격',' 초',.01,.1),('grid','탐색 격자 간격',' m',.05,1)]:number(motion,key,label,data['limits'][key],suffix,low,high)
        for key,label,suffix in [('yaw_rate','최대 회전 속도',' °/s'),('yaw_acceleration','최대 회전 가속도',' °/s²')]:number(motion,key,label,math.degrees(data['limits'][key]),suffix,.1,1000)
        camera=page('카메라 · 좌표 등록')
        for key,label in [('horizontal_fov','가로 시야각'),('vertical_fov','세로 시야각')]:number(camera,key,label,math.degrees(data['camera'][key]),' °',1,179)
        for key,label in [('min_range','최소 관측 거리'),('max_range','최대 관측 거리')]:number(camera,key,label,data['camera'][key],low=.001)
        number(camera,'registration_yaw','로컬 → 경기장 방향 차이',math.degrees(data['registration']['yaw']),' °',-360,360)
        for key,prefix in [('local_origin','로컬 원점'),('arena_origin','경기장 기준점')]:
            for i,axis in enumerate(('X','Y','Z')):number(camera,f'{key}.{i}',f'{prefix} {axis}',data['registration'][key][i],low=-1000)
        number(camera,'epoch','추정기 초기화 번호',data['registration']['epoch'],'',0,1000000)
        self.checks={}
        for key,label,current in [('survey','경계와 구역 연결을 실측했습니다',data.get('survey_confirmed',False)),('camera','카메라 관측 범위를 확인했습니다',data['camera'].get('verified',False)),('registration','로컬 좌표 등록을 확인했습니다',data['registration'].get('verified',False))]:
            cb=W.QCheckBox(label);cb.setChecked(current);self.checks[key]=cb;(arena if key=='survey' else camera).addRow(cb)
        self.error=W.QLabel();self.error.setWordWrap(True);outer.addWidget(self.error)
        row=W.QHBoxLayout();outer.addLayout(row);row.addWidget(button('취소',self.reject));row.addWidget(button('설정 적용',self.accept_values,True))
    def accept_values(self):
        d=copy.deepcopy(self.data)
        mode=self.clearance_mode.currentData()
        if mode!='uncertainty' or 'clearance_mode' in d['limits']:d['limits']['clearance_mode']=mode
        if mode=='fixed' or 'clearance_radius' in d['limits']:d['limits']['clearance_radius']=self.fields['clearance_radius'].value()
        for key,w in self.fields.items():
            value=w.value()
            if value==self.baseline[key]:continue
            if key.startswith(('lo.','hi.')):side,i=key.split('.');d['bounds'][0 if side=='lo' else 1][int(i)]=value
            elif key.startswith(('local_origin.','arena_origin.')):name,i=key.split('.');d['registration'][name][int(i)]=value
            elif key=='registration_yaw':d['registration']['yaw']=math.radians(value)
            elif key=='epoch':d['registration']['epoch']=int(value)
            elif key in ('horizontal_fov','vertical_fov'):d['camera'][key]=math.radians(value)
            elif key in ('min_range','max_range'):d['camera'][key]=value
            else:d['limits'][key]=math.radians(value) if key in ('yaw_rate','yaw_acceleration') else value
        d['survey_confirmed']=self.checks['survey'].isChecked();d['camera']['verified']=self.checks['camera'].isChecked();d['registration']['verified']=self.checks['registration'].isChecked()
        try:validate(d,require_mission=False)
        except (ValueError,TypeError) as e:self.error.setText(friendly_error(e)+'\n'+str(e));return
        # Region labels remain meaningful only when their rectangles fit the new arena.
        d['regions']=[r for r in d.get('regions',[]) if all(d['bounds'][0][i]<=r['bounds'][0][i]<r['bounds'][1][i]<=d['bounds'][1][i] for i in range(2))]
        self.data=d;self.accept()


class CalibrationView(W.QGraphicsView):
    clicked=Signal(float,float)
    def mousePressEvent(self,event):
        if event.button()==C.Qt.LeftButton:
            p=self.mapToScene(event_pos(event));self.clicked.emit(p.x(),p.y())
        else:super().mousePressEvent(event)
    def wheelEvent(self,event):self.scale(1.15 if event.angleDelta().y()>0 else 1/1.15,1.15 if event.angleDelta().y()>0 else 1/1.15)


class CalibrationDialog(W.QDialog):
    def __init__(self,filename,data,parent=None):
        super().__init__(parent);self.setWindowTitle('도면 맞추기 · 네 모서리를 클릭하세요');self.resize(850,700)
        self.pixels=[];self.calibration=None;self.filename=filename;self.data=data
        layout=W.QVBoxLayout(self);self.instruction=W.QLabel();self.instruction.setWordWrap(True);layout.addWidget(self.instruction)
        self.scene=W.QGraphicsScene();pix=G.QPixmap(filename)
        if pix.isNull():raise PlanningError('이미지 파일을 읽을 수 없습니다.')
        self.image_rect=pix.rect();self.scene.addPixmap(pix);self.view=CalibrationView(self.scene);self.view.setCursor(C.Qt.CrossCursor);self.view.clicked.connect(self.add_point);layout.addWidget(self.view,1)
        self.table=W.QTableWidget(4,2);self.table.setHorizontalHeaderLabels(['실제 X (m)','실제 Y (m)']);self.table.setVerticalHeaderLabels(['① 좌하단','② 우하단','③ 우상단','④ 좌상단']);self.table.setMaximumHeight(165);self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        lo,hi=data['bounds'];values=[[lo[0],lo[1]],[hi[0],lo[1]],[hi[0],hi[1]],[lo[0],hi[1]]]
        for i,p in enumerate(values):
            for j,v in enumerate(p):self.table.setItem(i,j,W.QTableWidgetItem(f'{v:g}'))
        layout.addWidget(self.table);self.error=W.QLabel('원본 도면의 방향을 기준으로 클릭합니다. 필요하면 실제 좌표를 표에서 수정하세요.');self.error.setWordWrap(True);layout.addWidget(self.error)
        row=W.QHBoxLayout();layout.addLayout(row);row.addWidget(button('다시 찍기',self.reset));row.addWidget(button('취소',self.reject));self.apply=button('도면에 적용',self.apply_points,True);row.addWidget(self.apply);self.update_instruction();C.QTimer.singleShot(0,lambda:self.view.fitInView(self.scene.sceneRect(),C.Qt.KeepAspectRatio))
    def update_instruction(self):
        names=['왼쪽 아래','오른쪽 아래','오른쪽 위','왼쪽 위']
        self.instruction.setText(f'{len(self.pixels)+1}/4 · 도면에서 경기장 {names[len(self.pixels)]} 모서리를 클릭하세요.' if len(self.pixels)<4 else '네 점 선택 완료 · 실제 좌표를 확인한 뒤 적용하세요.')
        self.apply.setEnabled(len(self.pixels)==4)
    def add_point(self,x,y):
        if len(self.pixels)>=4 or not self.image_rect.contains(int(x),int(y)):return
        self.pixels.append([x,y]);p=self.scene.addEllipse(x-3,y-3,6,6,G.QPen(G.QColor('#2463da')),G.QBrush(G.QColor('#2463da')));p.setZValue(5)
        label=self.scene.addSimpleText(str(len(self.pixels)));label.setPos(x+4,y);label.setFlag(W.QGraphicsItem.ItemIgnoresTransformations);self.update_instruction()
    def reset(self):
        self.pixels=[];self.scene.clear();self.scene.addPixmap(G.QPixmap(self.filename));self.update_instruction()
    def apply_points(self):
        try:
            meters=[[float(self.table.item(i,j).text()) for j in range(2)] for i in range(4)]
            self.calibration=calibrate(self.pixels,meters);self.accept()
        except (ValueError,TypeError) as e:self.error.setText('네 점이 겹치지 않는지, 실제 좌표가 숫자인지 확인하세요.\n'+str(e))
