"""Beginner-oriented desktop workflow: place → order → calculate/export."""
import copy
import math
import sys
from pathlib import Path
import numpy as np
from .qt_compat import C,G,W,Signal,STYLE,button
from .model import load,save,validate,PlanningError
from .mission_rules import mission_sequence
from .trajectory import generate,export
from .rover import predict
from .editor_forms import LABELS,COLORS,PropertyPanel,SettingsDialog,CalibrationDialog,default_object,friendly_error,object_label
from .editor_canvas import SCALE,MapView,Node,Toolbox,scene_point,world_point,draw_network

ROOT=Path(__file__).resolve().parents[1]

class Job(C.QThread):
    result=Signal(object)
    failed=Signal(str)
    def __init__(self,fn):super().__init__();self.fn=fn
    def run(self):
        try:self.result.emit(self.fn())
        except Exception as e:self.failed.emit(str(e))

class Editor(W.QMainWindow):
    def __init__(self,data):
        super().__init__()
        self.data=copy.deepcopy(data);self.saved_data=copy.deepcopy(data);self.filename=None
        self.data['sequence']=mission_sequence(self.data)
        self.path=None;self.trajectory=None;self.selected=None;self.active_tool=None;self.wall_start=None
        self.route_drawing=False;self.route_points=[];self.route_rover=None;self.job=None;self.busy=False
        self.undo_stack=[];self.redo_stack=[];self.revision=0;self.step=0;self._sync=False
        self.setWindowTitle('드론 경기장 플래너');self.resize(1480,900);self.setMinimumSize(1100,720);self.setStyleSheet(STYLE)
        self.timer=C.QTimer(self);self.timer.timeout.connect(self.tick);self.replay_index=0
        self.build_ui();self.redraw();self.set_step(0);C.QTimer.singleShot(0,self.fit_map)
        self.notify(self.data.get('scene_note') or '샘플 지도가 열렸습니다. 객체를 옮기거나 바로 「경로 계산」을 눌러 보세요.')

    def build_ui(self):
        self.workspace=W.QWidget();self.setCentralWidget(self.workspace);root=W.QVBoxLayout(self.workspace);root.setContentsMargins(18,14,18,12);root.setSpacing(12)
        header=W.QHBoxLayout();brand=W.QLabel('드론 경기장 플래너');brand.setObjectName('brand');header.addWidget(brand)
        sub=W.QLabel('지도를 그리면, 참고 비행 경로를 만듭니다');sub.setObjectName('muted');header.addWidget(sub);header.addStretch()
        for label,fn in [('새 지도',self.new_map),('전체 경기장 예시',self.open_sample),('불러오기',self.load_config),('지도 저장',self.save_config),('설정',self.config_dialog),('사용 방법',self.help_dialog)]:header.addWidget(button(label,fn))
        root.addLayout(header)
        row=W.QHBoxLayout();self.step_buttons=[]
        for i,text in enumerate(('1   지도 만들기','2   방문 순서','3   경로 확인 · 저장')):
            b=button(text,lambda _,s=i:self.set_step(s));b.setCheckable(True);self.step_buttons.append(b);row.addWidget(b)
        row.addStretch();self.undo_button=button('↶ 실행 취소',self.undo);self.redo_button=button('↷ 다시 실행',self.redo);row.addWidget(self.undo_button);row.addWidget(self.redo_button);root.addLayout(row)
        self.split=W.QSplitter();root.addWidget(self.split,1)
        self.left=W.QStackedWidget();self.left.setMinimumWidth(210);self.left.setMaximumWidth(330);self.split.addWidget(self.left)
        self.build_palette();self.build_sequence();self.build_results()
        center=W.QFrame();center.setObjectName('card');cl=W.QVBoxLayout(center);cl.setContentsMargins(14,14,14,14)
        self.guide_title=W.QLabel();self.guide_title.setStyleSheet('font-size:17px;font-weight:600;');cl.addWidget(self.guide_title)
        self.guide=W.QLabel();self.guide.setWordWrap(True);self.guide.setObjectName('muted');cl.addWidget(self.guide)
        tools=W.QHBoxLayout();tools.addWidget(button('선택 / 이동  Esc',self.cancel_tool));tools.addWidget(button('전체 보기',self.fit_map));tools.addWidget(button('＋',lambda:self.view.scale(1.25,1.25)));tools.addWidget(button('−',lambda:self.view.scale(.8,.8)));tools.addStretch()
        self.background_box=W.QCheckBox('도면');self.background_box.setChecked(True);self.labels_box=W.QCheckBox('이름');self.labels_box.setChecked(True);self.clearance_box=W.QCheckBox('안전 여유')
        for cb in (self.background_box,self.labels_box,self.clearance_box):tools.addWidget(cb);cb.toggled.connect(self.redraw)
        cl.addLayout(tools)
        layers=W.QHBoxLayout()
        for name in ('M1','M2','M3'):layers.addWidget(button(name+' 확대',lambda _,n=name:self.focus_region(n)))
        self.facility_box=W.QCheckBox('외곽·구획');self.facility_box.setChecked(True)
        self.roof_box=W.QCheckBox('천장');self.structure_edit_box=W.QCheckBox('구조 드래그 허용')
        for cb in (self.facility_box,self.roof_box,self.structure_edit_box):cb.hide();cb.toggled.connect(self.redraw)
        layers.addWidget(button('M3 복원',self.restore_m3))
        layers.addWidget(button('도로 편집',self.edit_roads))
        layers.addStretch();cl.addLayout(layers)
        self.readiness_label=W.QLabel();self.readiness_label.setWordWrap(True);self.readiness_label.setStyleSheet('color:#86591e;background:#fff6e5;padding:7px;');cl.addWidget(self.readiness_label)
        self.view=MapView(self);cl.addWidget(self.view,1)
        self.view.scene().selectionChanged.connect(self.scene_selected)
        meta=W.QHBoxLayout();self.coordinate_label=W.QLabel('X: 폭 방향 ↓   Y: 길이 방향 →');self.coordinate_label.setObjectName('muted');meta.addWidget(self.coordinate_label);meta.addStretch();meta.addWidget(W.QLabel('마우스 휠: 확대 · 빈 곳 드래그: 화면 이동'));cl.addLayout(meta)
        self.draw_bar=W.QWidget();dr=W.QHBoxLayout(self.draw_bar);dr.setContentsMargins(0,6,0,6);self.draw_label=W.QLabel();dr.addWidget(self.draw_label,1)
        dr.addWidget(button('마지막 점 취소',self.pop_route_point));dr.addWidget(button('그리기 취소',self.cancel_route));dr.addWidget(button('경로 그리기 완료',self.finish_route,True));cl.addWidget(self.draw_bar);self.draw_bar.hide()
        self.banner=W.QLabel();self.banner.setWordWrap(True);self.banner.setMinimumHeight(58);cl.addWidget(self.banner)
        self.detail_toggle=W.QToolButton();self.detail_toggle.setText('상세 정보 보기');self.detail_toggle.setCheckable(True);self.detail_toggle.toggled.connect(self.show_details);cl.addWidget(self.detail_toggle)
        self.log=W.QPlainTextEdit();self.log.setReadOnly(True);self.log.setMaximumHeight(100);self.log.hide();cl.addWidget(self.log)
        self.progress=W.QProgressBar();self.progress.setRange(0,0);self.progress.hide();cl.addWidget(self.progress)
        footer=W.QHBoxLayout();self.compute_button=button('경로 계산',self.make_trajectory,True);footer.addWidget(self.compute_button)
        self.preview_button=button('3D로 보기',self.preview);footer.addWidget(self.preview_button)
        self.play_button=button('▶ 재생',self.replay);footer.addWidget(self.play_button)
        self.export_button=button('JSON / 경로 저장',self.export_file,True);self.export_button.setToolTip('CSV: 참고 궤적 / 저장 창에서 JSON 선택: 전체 지도와 마커 ID까지 한 파일');footer.addWidget(self.export_button);cl.addLayout(footer)
        timeline=W.QHBoxLayout();self.time_label=W.QLabel('0.0 / 0.0 초');self.slider=W.QSlider(C.Qt.Horizontal);self.slider.setRange(0,0);self.slider.sliderPressed.connect(self.timer.stop);self.slider.valueChanged.connect(self.seek);timeline.addWidget(self.time_label);timeline.addWidget(self.slider,1);cl.addLayout(timeline)
        self.split.addWidget(center)
        right=W.QFrame();right.setObjectName('card');rl=W.QVBoxLayout(right);right.setMinimumWidth(300);right.setMaximumWidth(430)
        self.inspector=PropertyPanel();self.inspector.applied.connect(self.apply_properties);self.inspector.route_requested.connect(self.begin_route);rl.addWidget(self.inspector)
        row=W.QHBoxLayout();row.addWidget(button('복제',self.duplicate));row.addWidget(button('삭제',self.delete));rl.addLayout(row);self.split.addWidget(right);self.split.setSizes([220,900,350])
        bottom=W.QLabel('Crazyflie 2.1 · Flow Deck v2 · AI-deck   |   M1 개구부 → M2 사각 링 5개 → M3 로버   |   참고 경로 생성 전용');bottom.setObjectName('muted');root.addWidget(bottom)
        for key,fn in [('Ctrl+Z',self.undo),('Ctrl+Shift+Z',self.redo),('Ctrl+S',self.save_config),('Escape',self.cancel_tool)]:
            action=G.QAction(self);action.setShortcut(G.QKeySequence(key));action.triggered.connect(fn);self.addAction(action)

    def build_palette(self):
        page=W.QWidget();layout=W.QVBoxLayout(page);layout.setContentsMargins(0,0,8,0)
        title=W.QLabel('무엇을 놓을까요?');title.setStyleSheet('font-weight:600;font-size:16px;');layout.addWidget(title)
        label=W.QLabel('도구 선택 후 지도를 클릭하세요.\n목록에서 끌어 놓아도 됩니다.');label.setWordWrap(True);label.setObjectName('muted');layout.addWidget(label)
        self.toolbox=Toolbox();self.toolbox.itemClicked.connect(lambda item:self.set_tool(item.data(C.Qt.UserRole)));self.toolbox.setFixedHeight(310);layout.addWidget(self.toolbox)
        layout.addWidget(button('로버 경로 그리기',self.begin_route))
        layout.addWidget(button('로버만 미리 재생',self.preview_rover))
        layout.addWidget(button('배경 도면 맞추기',self.calibration_dialog))
        self.object_filter=W.QLineEdit();self.object_filter.setPlaceholderText('객체 이름 검색 (예: B04, net)');self.object_filter.textChanged.connect(self.filter_objects);layout.addWidget(self.object_filter)
        layout.addWidget(W.QLabel('배치된 객체'));self.object_list=W.QListWidget();self.object_list.setHorizontalScrollBarPolicy(C.Qt.ScrollBarAlwaysOff);self.object_list.setTextElideMode(C.Qt.ElideRight);self.object_list.currentRowChanged.connect(self.list_selected);layout.addWidget(self.object_list,1)
        self.left.addWidget(page)

    def build_sequence(self):
        page=W.QWidget();layout=W.QVBoxLayout(page);layout.setContentsMargins(0,0,8,0)
        label=W.QLabel('위에서 아래로 방문합니다');label.setStyleSheet('font-weight:600;font-size:16px;');layout.addWidget(label)
        tip=W.QLabel('마커·링·경유점을 놓으면 자동으로 추가됩니다. 같은 미션 안에서 순서를 바꾸세요.');tip.setWordWrap(True);tip.setObjectName('muted');layout.addWidget(tip)
        self.sequence_list=W.QListWidget();self.sequence_list.setDragDropMode(W.QAbstractItemView.InternalMove);self.sequence_list.model().rowsMoved.connect(lambda *args:C.QTimer.singleShot(0,self.sequence_dragged));self.sequence_list.currentRowChanged.connect(self.sequence_selected);layout.addWidget(self.sequence_list,1)
        row=W.QHBoxLayout();row.addWidget(button('↑ 위로',lambda:self.reorder(-1)));row.addWidget(button('↓ 아래로',lambda:self.reorder(1)));layout.addLayout(row)
        layout.addWidget(button('방문 순서에서 빼기',self.remove_target));self.mission_choice=W.QComboBox();self.mission_choice.addItems(['M1','M2','M3']);layout.addWidget(self.mission_choice)
        layout.addWidget(button('선택한 객체를 순서에 넣기',self.add_to_sequence));layout.addWidget(button('선택한 목표의 미션 변경',self.change_mission))
        tip=W.QLabel('기둥·벽은 방문하지 않고 피해 갑니다. 로버 추적 전환은 마지막입니다.');tip.setWordWrap(True);tip.setObjectName('muted');layout.addWidget(tip);self.left.addWidget(page)

    def build_results(self):
        page=W.QWidget();layout=W.QVBoxLayout(page);layout.setContentsMargins(0,0,8,0)
        title=W.QLabel('계산 결과');title.setStyleSheet('font-size:17px;font-weight:600;');layout.addWidget(title)
        self.result_summary=W.QLabel('아직 계산하지 않았습니다.\n\n「경로 계산」을 누르면 충돌 검사와 시간 궤적 생성을 한 번에 진행합니다.');self.result_summary.setWordWrap(True);layout.addWidget(self.result_summary)
        self.event_list=W.QListWidget();self.event_list.itemClicked.connect(self.jump_to_event);layout.addWidget(self.event_list,1)
        note=W.QLabel('CSV에는 시간, 위치, 방향, 속도, 가속도와 미션 이벤트가 저장됩니다. 실제 로버 추적·착륙은 온라인 제어 모듈이 담당합니다.');note.setWordWrap(True);note.setObjectName('muted');layout.addWidget(note);self.left.addWidget(page)

    def notify(self,message,error=None):
        color,bg=('#a33434','#fff0ee') if error else ('#245580','#eaf3ff')
        self.banner.setStyleSheet(f'color:{color};background:{bg};padding:10px;border-radius:6px;')
        self.banner.setText(message);self.log.setPlainText(str(error) if error else message)
        if error:self.detail_toggle.setText('오류 상세 정보 보기')
        else:self.detail_toggle.setText('상세 정보 보기')

    def show_details(self,checked):self.log.setVisible(checked)

    def set_step(self,step):
        self.step=step;self.left.setCurrentIndex(step)
        for i,b in enumerate(self.step_buttons):b.setChecked(i==step)
        texts=[('1. 지도에 객체를 배치하세요','객체는 드래그로 이동 · 높이·크기·마커 위치는 오른쪽에서 편집'),
               ('2. 드론이 방문할 순서를 정하세요','지도에 번호가 표시됩니다. 목록을 끌거나 위·아래 버튼으로 순서를 바꾸세요.'),
               ('3. 경로를 확인하고 파일로 저장하세요','경로 계산 → 재생 또는 3D 확인 → CSV 저장. 지도 수정 후에는 다시 계산합니다.')]
        self.guide_title.setText(texts[step][0]);self.guide.setText(texts[step][1])
        if step!=0:self.cancel_tool()

    def set_tool(self,kind):
        if not self.flush_properties():return
        self.timer.stop();self.route_drawing=False;self.route_points=[];self.wall_start=None;self.active_tool=kind;self.draw_bar.hide();self.view.setCursor(C.Qt.CrossCursor)
        self.guide_title.setText(f'{LABELS[kind]} 배치 중')
        self.guide.setText('벽의 시작점과 끝점을 차례로 클릭하세요. Esc로 취소합니다.' if kind=='wall' else '지도 안을 클릭하면 배치됩니다. 배치 후 선택 모드로 돌아갑니다. Esc로 취소합니다.')

    def cancel_tool(self):
        self.active_tool=None;self.wall_start=None;self.route_drawing=False;self.route_points=[];self.draw_bar.hide();self.view.unsetCursor();self.toolbox.clearSelection()
        self.redraw()
        if self.step==0:self.guide_title.setText('1. 지도에 객체를 배치하세요');self.guide.setText('객체는 드래그로 이동 · 높이·크기·마커 위치는 오른쪽에서 편집')

    def inside(self,x,y):
        lo,hi=self.data['bounds'];return lo[0]<=x<=hi[0] and lo[1]<=y<=hi[1]

    def canvas_click(self,x,y):
        if not self.inside(x,y):self.notify('경기장 테두리 안쪽을 클릭해 주세요.');return
        if self.route_drawing:self.route_click(x,y);return
        if self.active_tool=='wall':
            if self.wall_start is None:self.wall_start=[x,y];self.guide.setText('이제 벽의 끝점을 클릭하세요.');self.redraw();return
            start=self.wall_start;self.add('wall',*start,end=[x,y]);return
        if self.active_tool:self.add(self.active_tool,x,y)

    def target_mission(self,kind,y):
        if kind=='marker':return 'M1'
        if kind in ('ring','gate'):return 'M2'
        if kind=='rover':return 'M3'
        for region in self.data.get('regions',[]):
            if region['bounds'][0][1]<=y<=region['bounds'][1][1]:return region['id']
        return self.mission_choice.currentText()

    def insert_target(self,d,obj,mission=None):
        if obj['kind'] not in ('marker','ring','gate','waypoint','rover') and not obj.get('opening'):return
        if any(s['object']==obj['id'] for s in d['sequence']):return
        d['sequence'].append({'mission':mission or ('M1' if obj.get('mission_transition')=='M1_M2' else self.target_mission(obj['kind'],obj['position'][1])),'object':obj['id']})
        rover_ids={o['id'] for o in d['objects'] if o['kind']=='rover'}
        d['sequence'].sort(key=lambda s:(s['mission'],s['object'] in rover_ids))

    def add(self,kind,x,y,end=None):
        if self.busy or not self.flush_properties():return
        if not self.inside(x,y):self.notify('경기장 테두리 안쪽에 배치해 주세요.');return
        if kind=='start':
            existing=next((o for o in self.data['objects'] if o['kind']=='start'),None)
            if existing:self.move_object(existing['id'],x,y);self.cancel_tool();return
        if kind=='rover' and any(o['kind']=='rover' for o in self.data['objects']):
            self.notify('로버는 한 대를 사용합니다. 기존 로버를 선택해 이동하거나 경로를 바꿔 주세요.');return
        d=copy.deepcopy(self.data);o=default_object(kind,round(x,3),round(y,3));ids={a['id'] for a in d['objects']};i=1
        while f'{kind}{i}' in ids:i+=1
        o['id']=f'{kind}{i}'
        if kind=='gate':
            used={a.get('marker_id') for a in d['objects']}
            o['marker_id']=next((v for v in range(50) if v not in used),None)
        if kind=='wall':
            o['end']=end or [x,min(y+1,d['bounds'][1][1])]
            if np.linalg.norm(np.array(o['end'])-[x,y])<.01:o['end']=[x,max(d['bounds'][0][1],y-1)]
        if kind=='rover':
            # Reuse the stored position: mouse coordinates carry extra precision,
            # whereas object placement is rounded to millimeters.
            px,py=o['position'][:2]
            forward=max(0.,d['bounds'][1][1]-py)
            backward=max(0.,py-d['bounds'][0][1])
            next_y=py+min(.8,forward) if forward>=min(.8,backward) else py-min(.8,backward)
            o['route']=[o['position'][:2],[px,next_y]]
        d['objects'].append(o);self.insert_target(d,o)
        if self.commit(d,f'{LABELS[kind]} 배치',o['id']):self.cancel_tool();self.notify(f'{LABELS[kind]}을 배치했습니다. 오른쪽에서 높이·크기·방향을 확인하세요.')

    def move_object(self,name,x,y):
        if self.busy:return
        if not self.flush_properties():self.redraw();return
        d=copy.deepcopy(self.data);o=next((o for o in d['objects'] if o['id']==name),None)
        if o is None:return
        delta=np.array([x,y])-o['position'][:2];o['position'][:2]=[round(x,4),round(y,4)]
        if o['kind']=='wall':o['end']=(np.array(o['end'])+delta).tolist()
        if o['kind']=='rover':o['route']=(np.array(o['route'])+delta).tolist();o['route'][0]=o['position'][:2]
        self.commit(d,'객체 이동',name)

    def commit(self,data,message,selected=None):
        try:
            data['sequence']=mission_sequence(data)
            validate(data,require_mission=False)
        except (ValueError,TypeError) as e:
            self.notify(friendly_error(e),e);self.redraw();return False
        if data!=self.data:
            self.undo_stack.append(copy.deepcopy(self.data));self.undo_stack=self.undo_stack[-60:];self.redo_stack.clear();self.data=data;self.invalidate()
        if selected is not None:self.selected=selected
        if not any(o['id']==self.selected for o in self.data['objects']):self.selected=None
        self.redraw();self.refresh_inspector();self.notify(message+' · 경로를 바꿨다면 다시 계산하세요.');return True

    def invalidate(self):
        self.revision+=1;self.path=None;self.trajectory=None;self.timer.stop();self.event_list.clear();self.result_summary.setText('지도가 변경되었습니다.\n「경로 계산」을 눌러 새 경로를 만드세요.');self.slider.setRange(0,0);self.time_label.setText('0.0 / 0.0 초');self.sync_actions()

    def sync_actions(self):
        ready=self.trajectory is not None
        self.export_button.setEnabled(ready);self.play_button.setEnabled(ready);self.slider.setEnabled(ready)
        self.undo_button.setEnabled(bool(self.undo_stack));self.redo_button.setEnabled(bool(self.redo_stack))
        dirty=self.data!=self.saved_data or self.inspector.dirty
        self.setWindowTitle(('● ' if dirty else '')+'드론 경기장 플래너'+(f' — {self.filename.name}' if self.filename else ''))

    def undo(self):
        if self.busy or not self.undo_stack:return
        self.redo_stack.append(copy.deepcopy(self.data));self.data=self.undo_stack.pop();self.cancel_tool();self.invalidate();self.selected=None;self.redraw();self.refresh_inspector();self.notify('이전 상태로 되돌렸습니다.')
    def redo(self):
        if self.busy or not self.redo_stack:return
        self.undo_stack.append(copy.deepcopy(self.data));self.data=self.redo_stack.pop();self.cancel_tool();self.invalidate();self.selected=None;self.redraw();self.refresh_inspector();self.notify('변경을 다시 적용했습니다.')

    def refresh_inspector(self):self.inspector.show_object(next((o for o in self.data['objects'] if o['id']==self.selected),None))
    def flush_properties(self):
        if not self.inspector.dirty:return True
        return self.apply_properties()
    def apply_properties(self,value=None):
        try:
            if value is None:value=self.inspector.read()
            if value is None:return True
            d=copy.deepcopy(self.data);old=self.inspector.obj['id'];index=next(i for i,o in enumerate(d['objects']) if o['id']==old);d['objects'][index]=value
            for s in d['sequence']:
                if s['object']==old:
                    s['object']=value['id']
                    if value['kind']=='gate':s['mission']='M1' if value.get('mission_transition')=='M1_M2' else 'M2'
            d['sequence'].sort(key=lambda item:item['mission'])
            return self.commit(d,'속성을 적용했습니다',value['id'])
        except (ValueError,TypeError,StopIteration) as e:self.notify('입력한 값이 올바른 숫자인지 확인해 주세요.',e);return False

    def select(self,obj):
        if self.inspector.dirty and self.inspector.obj and self.inspector.obj['id']!=obj['id'] and not self.flush_properties():return False
        same=self.selected==obj['id'];self.selected=obj['id']
        if not same or self.inspector.obj is None:self.refresh_inspector()
        self._sync=True
        for row,o in enumerate(self.data['objects']):
            if o['id']==self.selected:self.object_list.setCurrentRow(row)
        for row,s in enumerate(self.data['sequence']):
            if s['object']==self.selected:self.sequence_list.setCurrentRow(row);self.mission_choice.setCurrentText(s['mission'])
        for item in self.view.scene().items():
            if isinstance(item,Node):item.setSelected(item.obj['id']==self.selected)
        self._sync=False;return True
    def list_selected(self,index):
        if not self._sync and 0<=index<len(self.data['objects']):self.select(self.data['objects'][index])
    def sequence_selected(self,index):
        if self._sync or not 0<=index<len(self.data['sequence']):return
        name=self.data['sequence'][index]['object'];self.select(next(o for o in self.data['objects'] if o['id']==name))
    def scene_selected(self):
        if self._sync:return
        nodes=[i for i in self.view.scene().selectedItems() if isinstance(i,Node)]
        if nodes:self.select(nodes[0].obj)

    def delete(self):
        if not self.selected or self.busy:return
        o=next(o for o in self.data['objects'] if o['id']==self.selected)
        if o['kind']=='start':self.notify('출발 위치는 반드시 하나 있어야 합니다. 드래그해서 옮겨 주세요.');return
        d=copy.deepcopy(self.data);d['objects']=[o for o in d['objects'] if o['id']!=self.selected];d['sequence']=[s for s in d['sequence'] if s['object']!=self.selected];self.commit(d,'객체를 삭제했습니다')
    def duplicate(self):
        if not self.selected or not self.flush_properties():return
        obj=next(o for o in self.data['objects'] if o['id']==self.selected)
        if obj['kind'] in ('start','rover'):self.notify('출발 위치와 로버는 하나만 사용합니다.');return
        d=copy.deepcopy(self.data);o=copy.deepcopy(obj);i=2;ids={x['id'] for x in d['objects']}
        while f"{obj['id']}_{i}" in ids:i+=1
        o['id']=f"{obj['id']}_{i}";dx=.3 if o['position'][0]+.3<=d['bounds'][1][0] else -.3;o['position'][0]+=dx
        if o['kind']=='wall':o['end'][0]+=dx
        if o['kind']=='marker':o['marker_id']=None
        d['objects'].append(o);self.insert_target(d,o);self.commit(d,'객체를 복제했습니다',o['id'])

    def add_to_sequence(self):
        if not self.selected or not self.flush_properties():return
        o=next(o for o in self.data['objects'] if o['id']==self.selected)
        if o['kind'] not in ('marker','ring','gate','waypoint','rover') and not o.get('opening'):self.notify('기둥·벽·금지 구역은 방문 대상이 아닙니다.');return
        d=copy.deepcopy(self.data);fixed={'marker':'M1','ring':'M2','rover':'M3'}.get(o['kind']);self.insert_target(d,o,fixed or self.mission_choice.currentText());self.commit(d,'방문 순서에 추가했습니다',self.selected)
    def change_mission(self):
        d=copy.deepcopy(self.data)
        for s in d['sequence']:
            if s['object']==self.selected:s['mission']=self.mission_choice.currentText()
        d['sequence'].sort(key=lambda s:s['mission']);self.commit(d,'미션을 변경했습니다',self.selected)
    def reorder(self,direction):
        row=self.sequence_list.currentRow();target=row+direction
        if row<0 or not 0<=target<len(self.data['sequence']):return
        d=copy.deepcopy(self.data);d['sequence'][row],d['sequence'][target]=d['sequence'][target],d['sequence'][row];self.commit(d,'방문 순서를 바꿨습니다',self.selected)
    def sequence_dragged(self):
        if self._sync:return
        ids=[self.sequence_list.item(i).data(C.Qt.UserRole) for i in range(self.sequence_list.count())]
        old={s['object']:s for s in self.data['sequence']}
        if set(ids)!=set(old):self.redraw();return
        d=copy.deepcopy(self.data);d['sequence']=[copy.deepcopy(old[i]) for i in ids];self.commit(d,'방문 순서를 바꿨습니다',self.selected)
    def remove_target(self):
        d=copy.deepcopy(self.data);d['sequence']=[s for s in d['sequence'] if s['object']!=self.selected];self.commit(d,'방문 순서에서 제외했습니다. 객체는 지도에 남아 있습니다',self.selected)

    def begin_route(self):
        if not self.flush_properties():return
        rover=next((o for o in self.data['objects'] if o['id']==self.selected and o['kind']=='rover'),None) or next((o for o in self.data['objects'] if o['kind']=='rover'),None)
        if rover is None:self.set_tool('rover');self.notify('먼저 지도에 로버를 놓아 주세요. 그다음 「로버 경로 그리기」를 누르세요.');return
        self.set_step(0);self.timer.stop();self.active_tool=None;self.wall_start=None;self.route_drawing=True;self.route_rover=rover['id'];self.route_points=[];self.draw_bar.show();self.draw_label.setText('지도에서 점을 차례로 클릭하세요.');self.view.setCursor(C.Qt.CrossCursor)
        self.guide_title.setText('로버가 달릴 경로를 그리세요');self.guide.setText('출발점부터 순서대로 클릭 → 경로 그리기 완료. 속도와 정지 시간은 오른쪽 표에서 수정합니다.')
    def route_click(self,x,y):
        if not self.inside(x,y):return
        point=[round(x,3),round(y,3)]
        if not self.route_points or np.linalg.norm(np.array(point)-self.route_points[-1])>.02:self.route_points.append(point)
        self.draw_label.setText(f'{len(self.route_points)}개 점 선택 · 완료하면 기존 경로를 바꿉니다.');self.redraw()
    def pop_route_point(self):
        if self.route_points:self.route_points.pop();self.redraw();self.draw_label.setText(f'{len(self.route_points)}개 점 선택')
    def finish_route(self):
        if not self.route_drawing:return
        if len(self.route_points)<2:self.notify('로버 경로는 두 점 이상 클릭해 주세요.');return
        d=copy.deepcopy(self.data);rover=next(o for o in d['objects'] if o['id']==self.route_rover);rover.update(route=copy.deepcopy(self.route_points),speeds=[rover.get('speeds',[.2])[0]]*(len(self.route_points)-1),dwell=[0.]*len(self.route_points),pattern='once');rover['position'][:2]=self.route_points[0]
        if self.commit(d,'로버 경로를 적용했습니다. 구간 속도와 로버 마커 ID를 속성에서 확인하세요',rover['id']):self.cancel_tool()
    def cancel_route(self):self.cancel_tool();self.notify('경로 그리기를 취소했습니다. 기존 경로는 유지됩니다.')

    def fit_map(self):
        self.view.setSceneRect(self.view.scene().sceneRect());self.view.fitInView(self.view.sceneRect(),C.Qt.KeepAspectRatio)
    def focus_region(self,name):
        for r in self.data.get('regions',[]):
            if r['id']==name:
                a,b=r['bounds'];rect=C.QRectF((a[1]-.3)*SCALE,(a[0]-.3)*SCALE,(b[1]-a[1]+.6)*SCALE,(b[0]-a[0]+.6)*SCALE);self.view.setSceneRect(rect);self.view.fitInView(rect,C.Qt.KeepAspectRatio)
    def filter_objects(self,*args):
        if not hasattr(self,'object_list'):return
        query=self.object_filter.text().lower()
        for i in range(self.object_list.count()):self.object_list.item(i).setHidden(query not in self.object_list.item(i).text().lower())
    def restore_m3(self):
        if not self.flush_properties():return
        from .mission_arena import restore_m3
        self.commit(restore_m3(self.data),'M3 4×7m와 기존 도로·건물을 복원했습니다. M1/M2 배치는 유지합니다.')

    def edit_roads(self):
        if not self.flush_properties():return
        if not self.data.get('road_network'):self.notify('R3 기준 지도에서 사용할 수 있는 도로 경계 편집입니다.');return
        from .road_editor import RoadEditor
        dialog=RoadEditor(self.data['road_network'],self.data['bounds'],self)
        if dialog.exec():
            d=copy.deepcopy(self.data);d['road_network']=dialog.network;self.commit(d,'도로 경계를 변경했습니다. 로버 경로를 다시 검사하세요.')
    def preview_rover(self):
        if not self.flush_properties():return
        from .rover import validate_routes
        from .rover_preview import RoverPreview
        try:
            validate(self.data,require_mission=False);validate_routes(self.data)
            if not any(o['kind']=='rover' for o in self.data['objects']):self.notify('로버를 배치하고 도로 위에 경로를 그려 주세요.');return
            RoverPreview(self.data,self).exec()
        except ValueError as e:self.notify(friendly_error(e),e)
    def redraw(self,*args):
        if not hasattr(self,'view'):return
        self.timer.stop();self.play_button.setText('▶ 재생');self._sync=True;scene=self.view.scene();scene.blockSignals(True);scene.clear();self.object_list.clear();self.sequence_list.clear()
        lo,hi=self.data['bounds'];scene.setSceneRect((lo[1]-.6)*SCALE,(lo[0]-.8)*SCALE,(hi[1]-lo[1]+1.2)*SCALE,(hi[0]-lo[0]+1.7)*SCALE)
        for region in self.data.get('regions',[]):
            a,b=region['bounds'];color=G.QColor({'M1':'#edf5ff','M2':'#f0edff','M3':'#eaf7f0'}.get(region['id'],'#f5f7fa'));rect=scene.addRect(a[1]*SCALE,a[0]*SCALE,(b[1]-a[1])*SCALE,(b[0]-a[0])*SCALE,G.QPen(C.Qt.NoPen),G.QBrush(color));rect.setZValue(-20)
            label=scene.addSimpleText(region['id']);label.setPos(a[1]*SCALE+10,(lo[0]-.6)*SCALE);label.setBrush(G.QColor('#4f6680'))
        if self.background_box.isChecked() and self.data.get('background') and self.data.get('calibration'):
            filename=Path(self.data['background']);filename=filename if filename.is_absolute() else ROOT/filename;pix=G.QPixmap(str(filename))
            if not pix.isNull():
                h=np.asarray(self.data['calibration']['matrix']);transform=G.QTransform(SCALE*h[1,0],SCALE*h[0,0],h[2,0],SCALE*h[1,1],SCALE*h[0,1],h[2,1],SCALE*h[1,2],SCALE*h[0,2],h[2,2]);item=scene.addPixmap(pix);item.setTransform(transform);item.setOpacity(.18);item.setZValue(-10)
        grid=G.QPen(G.QColor('#d5e0eb'),.7)
        for x in np.arange(lo[0],hi[0]+.01,.5):scene.addLine(lo[1]*SCALE,x*SCALE,hi[1]*SCALE,x*SCALE,grid).setZValue(-6)
        for y in np.arange(lo[1],hi[1]+.01,.5):scene.addLine(y*SCALE,lo[0]*SCALE,y*SCALE,hi[0]*SCALE,grid).setZValue(-6)
        if self.data.get('road_network'):draw_network(scene,self.data['road_network'])
        for y in np.arange(lo[1],hi[1]+.01,1):label=scene.addSimpleText(f'{y:g}m');label.setPos(y*SCALE-8,hi[0]*SCALE+8)
        for x in np.arange(lo[0],hi[0]+.01,1):label=scene.addSimpleText(f'{x:g}m');label.setPos(lo[1]*SCALE-32,x*SCALE-8)
        scene.addRect(lo[1]*SCALE,lo[0]*SCALE,(hi[1]-lo[1])*SCALE,(hi[0]-lo[0])*SCALE,G.QPen(G.QColor('#7b91aa'),1.5))
        for obj in self.data['objects']:
            visible=not (obj.get('layer')=='roof' and not self.roof_box.isChecked() or obj.get('layer')=='facility' and not self.facility_box.isChecked())
            if visible:scene.addItem(Node(self,obj))
            item=W.QListWidgetItem(f"{object_label(obj)} · {obj['id']}"+(f"  [ID {obj['marker_id'] if obj['marker_id'] is not None else '미정'}]" if 'marker_id' in obj else ''));item.setData(C.Qt.UserRole,obj['id']);self.object_list.addItem(item)
            if obj['kind']=='rover':self.polyline(obj['route'],COLORS['rover'],True)
        for i,s in enumerate(self.data['sequence']):
            o=next(o for o in self.data['objects'] if o['id']==s['object']);item=W.QListWidgetItem(f"{i+1}   {s['mission']}  {LABELS[o['kind']]}\n     {o['id']}");item.setData(C.Qt.UserRole,o['id']);self.sequence_list.addItem(item)
        if self.path:self.polyline([p['position'][:2] for p in self.path['points']],'#2463da')
        if self.route_points:self.polyline(self.route_points,COLORS['rover'])
        if self.wall_start:
            p=scene_point(*self.wall_start);scene.addEllipse(p.x()-5,p.y()-5,10,10,G.QPen(G.QColor('#2463da')),G.QBrush(G.QColor('#2463da')))
        for i,o in enumerate(self.data['objects']):
            if o['id']==self.selected:self.object_list.setCurrentRow(i)
        for i,s in enumerate(self.data['sequence']):
            if s['object']==self.selected:self.sequence_list.setCurrentRow(i)
        scene.blockSignals(False);self._sync=False;self.sync_actions()
        self.filter_objects()
        from .facility import readiness
        findings=readiness(self.data)
        compact=[s for s in findings if '통과' in s]
        compact.extend(s for s in findings if s.startswith('근접 배치:'))
        compact.insert(0,'계획 상태: '+('방문 순서 미설정 · ' if not self.data['sequence'] else '')+'출발점·실측 상태 확인 필요 (자세한 내용은 마우스를 올리세요)')
        self.readiness_label.setText('\n'.join(compact));self.readiness_label.setToolTip('\n'.join(findings));self.readiness_label.setVisible(bool(findings) and (bool(self.data.get('reference_source')) or self.data['limits'].get('clearance_mode')=='fixed'))
        if self.trajectory:self.create_replay_items();self.seek(self.slider.value())
    def polyline(self,pts,color,dashed=False):
        if not pts:return
        path=G.QPainterPath(scene_point(*pts[0]))
        for p in pts[1:]:path.lineTo(scene_point(*p))
        pen=G.QPen(G.QColor(color),2.5,C.Qt.DashLine if dashed else C.Qt.SolidLine);item=self.view.scene().addPath(path,pen);item.setZValue(3)
        for p in pts:
            q=scene_point(*p);dot=self.view.scene().addEllipse(q.x()-2,q.y()-2,4,4,G.QPen(G.QColor(color)),G.QBrush(G.QColor(color)));dot.setZValue(4)

    def launch(self,fn,done):
        if self.busy:return
        self.busy=True;self.workspace.setEnabled(False);self.progress.show();self.job=Job(fn)
        self.job.result.connect(done);self.job.failed.connect(self.job_failed);self.job.finished.connect(self.job_finished);self.job.start()
    def job_failed(self,error):self.notify(friendly_error(error),error)
    def job_finished(self):self.busy=False;self.workspace.setEnabled(True);self.progress.hide();self.sync_actions()
    def make_trajectory(self):
        if self.busy or not self.flush_properties():return
        self.cancel_tool();self.invalidate();self.redraw();self.set_step(2);self.notify('M1 진입 경로와 M2 사각 링의 통과 순서·높이를 계산하고 있습니다.')
        self.launch(lambda:generate(copy.deepcopy(self.data)),self.accept_trajectory)
    def make_path(self):self.make_trajectory()
    def accept_trajectory(self,result):
        self.trajectory=result;self.path=result['path'];rows=result['samples'];self.slider.setRange(0,len(rows)-1);self.slider.setValue(0)
        unknown=sum(o.get('marker_id') is None for o in self.data['objects'] if o['kind'] in ('marker','rover') or 'marker_id' in o)
        self.result_summary.setText(f"경로 계산 완료\n\n예상 시간  {rows[-1]['timestamp']:.1f}초\n방문 목표  {len(self.data['sequence'])}개\n파일 표본  {len(rows):,}개\n마커 ID 미정  {unknown}개\n\n{('지정 이격거리로 검사했습니다. 지도 오차 전체는 미보장입니다.' if self.data['limits'].get('clearance_mode')=='fixed' else '지도 오차를 포함해 검사한 참고 경로입니다.')}")
        self.event_list.clear()
        labels={'START':'출발','TAKEOFF':'수직 이륙 완료','OBSERVE_MARKER':'마커 관측','APPROACH':'진입','CROSS_RING':'링 통과','CROSS_GATE':'문 통과','EXIT':'이탈','WAYPOINT':'경유점','HANDOFF_ONLINE_TRACKING':'로버 추적 전환'}
        for i,row in enumerate(rows):
            if row['event_type']=='TRANSIT':continue
            item=W.QListWidgetItem(f"{row['timestamp']:.1f}초  {labels.get(row['event_type'],row['event_type'])}\n{row['object_id']}");item.setData(C.Qt.UserRole,i);self.event_list.addItem(item)
        self.redraw();self.notify(f"경로 계산 완료 · {rows[-1]['timestamp']:.1f}초. 재생으로 확인한 뒤 「CSV 저장」을 누르세요.\n실측·카메라 확인 등 {len(result['warnings'])}건의 참고 사항이 있습니다.");self.log.setPlainText('\n'.join(result['warnings']))
    def validate_map(self):
        try:validate(self.data);self.notify('지도 입력이 올바릅니다. 경로 계산을 누르면 충돌 검사도 진행합니다.')
        except ValueError as e:self.notify(friendly_error(e),e)

    def create_replay_items(self):
        scene=self.view.scene();self.drone_dot=scene.addEllipse(-6,-6,12,12,G.QPen(G.QColor('#123cad'),2),G.QBrush(G.QColor('#78b9ff')));self.drone_dot.setZValue(30)
        self.rover_dots={o['id']:scene.addEllipse(-5,-5,10,10,G.QPen(G.QColor('#a32061'),2),G.QBrush(G.QColor('#ff94c6'))) for o in self.data['objects'] if o['kind']=='rover'}
        for dot in self.rover_dots.values():dot.setZValue(30)
    def replay(self):
        if not self.trajectory:return
        if self.timer.isActive():self.timer.stop();self.play_button.setText('▶ 이어 재생');return
        if self.slider.value()>=len(self.trajectory['samples'])-1:self.slider.setValue(0)
        self.play_button.setText('Ⅱ 일시 정지');self.timer.start(round(self.data['limits']['dt']*1000))
    def tick(self):
        if not self.trajectory:self.timer.stop();return
        index=min(self.slider.value()+1,len(self.trajectory['samples'])-1);self.slider.setValue(index);self.replay_index=index
        if index==len(self.trajectory['samples'])-1:self.timer.stop();self.play_button.setText('↻ 다시 재생')
    def seek(self,index):
        if not self.trajectory or not hasattr(self,'drone_dot'):return
        row=self.trajectory['samples'][min(index,len(self.trajectory['samples'])-1)]
        try:
            self.drone_dot.setPos(scene_point(row['x'],row['y']))
            for o in self.data['objects']:
                if o['kind']=='rover':p,_=predict(o,row['timestamp']);self.rover_dots[o['id']].setPos(scene_point(*p[:2]))
        except RuntimeError:return # Scene replacement is completed by redraw().
        self.time_label.setText(f"{row['timestamp']:.1f} / {self.trajectory['samples'][-1]['timestamp']:.1f} 초")
        self.coordinate_label.setText(f"높이 {row['z']:.2f} m · 방향 {math.degrees(row['yaw'])%360:.1f}° · {row['mission_id']}")
    def jump_to_event(self,item):self.timer.stop();self.slider.setValue(item.data(C.Qt.UserRole))
    def preview(self):
        if not self.flush_properties():return
        from .visualize import draw
        from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg,NavigationToolbar2QT
        dialog=W.QDialog(self);dialog.setWindowTitle('3D 경로 확인');dialog.resize(950,760);layout=W.QVBoxLayout(dialog)
        layout.addWidget(W.QLabel('마우스로 끌어서 회전 · 도구 모음으로 확대 / 저장'))
        roof=W.QCheckBox('천장·처짐 범위 표시 (숨겨도 충돌 검사에는 포함)');layout.addWidget(roof)
        canvas=FigureCanvasQTAgg(draw(self.data,self.path,True));layout.addWidget(NavigationToolbar2QT(canvas,dialog));layout.addWidget(canvas)
        def refresh():draw(self.data,self.path,True,figure=canvas.figure,show_roof=roof.isChecked());canvas.draw()
        roof.toggled.connect(refresh);dialog.exec()
    def export_file(self):
        if not self.flush_properties() or not self.trajectory:return
        filename,filter_name=W.QFileDialog.getSaveFileName(self,'참고 궤적 저장',str(ROOT/'outputs/mission_reference.json'),'JSON 파일 (*.json);;CSV 파일 (*.csv);;YAML 파일 (*.yaml)')
        if not filename:return
        suffix='.json' if filter_name.startswith('JSON') else '.yaml' if filter_name.startswith('YAML') else '.csv'
        if not Path(filename).suffix:filename+=suffix
        data=copy.deepcopy(self.data);self.notify('현재 지도를 다시 검증하고 참고 궤적을 저장합니다.')
        self.launch(lambda:export(data,filename),lambda result:self.notify(f'참고 궤적을 저장했습니다.\n{filename}'))

    def save_to(self,filename):
        if not self.flush_properties():return False
        try:save(self.data,filename,require_mission=False)
        except (ValueError,OSError) as e:self.notify('지도 파일을 저장하지 못했습니다.',e);return False
        self.filename=Path(filename);self.saved_data=copy.deepcopy(self.data);self.sync_actions();self.notify(f'지도 저장 완료 · {filename}');return True
    def save_config(self):
        if not self.flush_properties():return False
        filename,filter_name=W.QFileDialog.getSaveFileName(self,'지도 저장',str(self.filename or ROOT/'configs/my_arena.yaml'),'YAML 지도 (*.yaml);;JSON 지도 (*.json)')
        if not filename:return False
        if not Path(filename).suffix:filename+='.json' if filter_name.startswith('JSON') else '.yaml'
        return self.save_to(filename)
    def confirm_discard(self):
        if self.data==self.saved_data and not self.inspector.dirty:return True
        answer=W.QMessageBox.question(self,'지도 변경 사항','현재 지도의 변경 사항을 저장할까요?',W.QMessageBox.Save|W.QMessageBox.Discard|W.QMessageBox.Cancel,W.QMessageBox.Save)
        if answer==W.QMessageBox.Save:return self.save_config()
        return answer==W.QMessageBox.Discard
    def replace_project(self,data,filename=None):
        self.data=copy.deepcopy(data);self.saved_data=copy.deepcopy(data);self.filename=Path(filename) if filename else None;self.selected=None;self.undo_stack=[];self.redo_stack=[];self.inspector.show_object(None);self.cancel_tool();self.invalidate();self.redraw();self.set_step(0);self.fit_map()
    def new_map(self):
        if not self.confirm_discard():return
        d=copy.deepcopy(self.data);lo,hi=d['bounds'];start=default_object('start',(lo[0]+hi[0])/2,lo[1]+min(1.,(hi[1]-lo[1])/2));start['id']='start';start['position'][2]=(lo[2]+hi[2])/2;start['yaw']=math.pi/2;d['objects']=[start]+[o for o in d['objects'] if o.get('layer')=='city'];d['sequence']=[]
        for key in ('reference_source','scene_note'):d.pop(key,None)
        self.replace_project(d);self.notify('새 지도를 만들었습니다. 왼쪽에서 마커나 경유점을 골라 지도에 놓아 보세요.')
    def open_sample(self):
        if self.confirm_discard():self.replace_project(load(ROOT/'configs/m1_m2_five_rings.json',require_mission=False));self.notify('M1 개구부와 M2 사각 링 5개의 예시 배치입니다. 실제 위치·높이·마커 ID로 수정하세요.')
    def open_demo(self):
        if self.confirm_discard():self.replace_project(load(ROOT/'configs/r3_demo.json'));self.notify('M2→M3 가상 접근 체험입니다. 출발점과 로버 경로는 예시이며 M1 개구부를 통과하는 전체 비행이 아닙니다.')
    def load_config(self):
        if not self.confirm_discard():return
        filename,_=W.QFileDialog.getOpenFileName(self,'지도 불러오기',str(ROOT/'configs'),'지도 파일 (*.yaml *.yml *.json)')
        if not filename:return
        try:self.replace_project(load(filename,require_mission=False),filename);self.notify('지도를 불러왔습니다.')
        except (ValueError,OSError) as e:self.notify('지도를 불러오지 못했습니다.',e)
    def config_dialog(self):
        if not self.flush_properties():return
        dialog=SettingsDialog(self.data,self)
        if dialog.exec()==W.QDialog.Accepted:self.commit(dialog.data,'경기장·비행 설정을 적용했습니다',self.selected);self.fit_map()
    def calibration_dialog(self):
        if not self.flush_properties():return
        filename,_=W.QFileDialog.getOpenFileName(self,'배경 도면 선택',str(ROOT/'maps'),'도면 이미지 (*.png *.jpg *.jpeg)')
        if not filename:return
        try:dialog=CalibrationDialog(filename,self.data,self)
        except ValueError as e:self.notify(str(e),e);return
        if dialog.exec()==W.QDialog.Accepted:
            d=copy.deepcopy(self.data);d['background']=str(Path(filename).resolve());d['calibration']=dialog.calibration;self.commit(d,'배경 도면을 맞췄습니다. 네 점의 일치는 실측 정확도 보증이 아닙니다',self.selected);self.fit_map()
    def help_dialog(self):
        W.QMessageBox.information(self,'처음 사용하는 분을 위한 안내',
            '① 지도 만들기\n왼쪽 도구를 누르고 지도에 클릭하세요. 객체는 끌어서 옮깁니다. 사각 링의 높이와 가로·세로를 속성에서 수정합니다.\n\n'
            '② 방문 순서\n마커·링·경유점은 자동 추가됩니다. 위·아래 버튼으로 순서를 바꿉니다. M1→M2 개구부 뒤에 M2 링 5개를 배치하세요.\n\n'
            '③ 경로 확인·저장\n「경로 계산」 한 번으로 검사와 궤적을 만듭니다. 재생 또는 3D로 확인하고 JSON으로 저장합니다.\n\n'
            '방향은 모두 도(°)로 입력합니다. 90°는 지도 오른쪽입니다.\n각 링의 마커 ID와 위/아래 부착 위치를 설정하세요.\n'
            'Esc: 그리기 취소 / Ctrl+Z: 실행 취소 / Ctrl+S: 지도 저장\n\n'
            '지도 저장은 편집 내용을, CSV 저장은 계산된 참고 궤적을 저장합니다. 실제 비행 명령은 보내지 않습니다.')
    def closeEvent(self,event):
        if self.busy:self.notify('계산이 끝나면 창을 닫을 수 있습니다.');event.ignore();return
        if not self.confirm_discard():event.ignore();return
        self.timer.stop();event.accept()

def run(data):
    app=W.QApplication.instance() or W.QApplication(sys.argv);app.setApplicationName('드론 경기장 플래너');window=Editor(data);window.show();return app.exec()
