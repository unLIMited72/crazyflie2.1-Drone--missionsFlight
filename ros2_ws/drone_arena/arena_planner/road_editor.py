"""Transactional road vertex editor: drag handles or edit world-coordinate table."""
import copy
import math
import weakref
from .qt_compat import C,G,W,button
from .road_network import entries,rings,world,validate_network
from .editor_canvas import scene_point,world_point,SCALE,draw_network

class RoadView(W.QGraphicsView):
    def __init__(self,dialog):
        super().__init__();self.dialog_ref=weakref.ref(dialog)
    def mouseReleaseEvent(self,event):
        super().mouseReleaseEvent(event)
        dialog=self.dialog_ref()
        if dialog is None:return
        _,_,ring=dialog.current();points=world(dialog.network,ring)
        for item in self.scene().items():
            if item.data(0)!='road_vertex':continue
            index=item.data(1);p=world_point(item.pos())
            if abs(p[0]-points[index][0])+abs(p[1]-points[index][1])>1e-8:
                # Handles are plain Qt items. No Python item/view/dialog cycle.
                C.QTimer.singleShot(0,lambda i=index,q=p:dialog.change_point(i,q));break

class RoadEditor(W.QDialog):
    def __init__(self,network,bounds,parent=None):
        super().__init__(parent);self.network=copy.deepcopy(network);self.bounds=bounds;self.items=list(entries(self.network));self.sync=False;self.invalid_input=False
        self.setWindowTitle('R3 도로 편집 · 노면 / 섬 / 횡단보도 / 경계선');self.resize(1150,800)
        root=W.QVBoxLayout(self);tip=W.QLabel('항목 선택 → 노란 점 드래그 또는 좌표 수정 → 적용. X/Y는 경기장 미터 좌표입니다.\n노면과 도색은 독립 항목입니다. 노면 수정 시 도색도 맞춰 주세요. 잘못된 다각형은 적용되지 않습니다.');tip.setWordWrap(True);root.addWidget(tip)
        row=W.QHBoxLayout();root.addLayout(row,1)
        left=W.QVBoxLayout();row.addLayout(left)
        self.choice=W.QComboBox()
        labels={'road_surfaces':'주행 노면','islands':'보도 / 섬','grass_insets':'잔디','curb_markings':'노란 경계선','crosswalks':'횡단보도'}
        for kind,i,v in self.items:self.choice.addItem(f"{labels[kind]} · {v.get('id',i+1)}")
        left.addWidget(self.choice);self.ring_choice=W.QComboBox();left.addWidget(self.ring_choice)
        self.table=W.QTableWidget();self.table.setColumnCount(2);self.table.setHorizontalHeaderLabels(['X (m)','Y (m)']);self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch);self.table.setMaximumWidth(260);left.addWidget(self.table,1)
        self.view=RoadView(self);self.view.setScene(W.QGraphicsScene(self));self.view.setRenderHint(G.QPainter.Antialiasing);row.addWidget(self.view,1)
        self.error=W.QLabel();self.error.setWordWrap(True);root.addWidget(self.error)
        footer=W.QHBoxLayout();footer.addStretch();footer.addWidget(button('취소',self.reject));footer.addWidget(button('전체 변경 적용',self.apply,True));root.addLayout(footer)
        self.choice.currentIndexChanged.connect(self.choose);self.ring_choice.currentIndexChanged.connect(self.refresh);self.table.cellChanged.connect(self.table_changed);self.choose()
    def choose(self,*args):
        self.ring_choice.blockSignals(True);self.ring_choice.clear()
        kind,_,v=self.items[self.choice.currentIndex()]
        for i in range(len(rings(kind,v))):self.ring_choice.addItem('외곽 / 본체' if i==0 else f'내부 섬 {i}')
        self.ring_choice.blockSignals(False);self.refresh()
    def current(self):
        kind,_,v=self.items[self.choice.currentIndex()];return kind,v,rings(kind,v)[max(0,self.ring_choice.currentIndex())]
    def refresh(self,*args):
        self.sync=True;self.table.blockSignals(True);scene=self.view.scene();scene.clear();draw_network(scene,self.network)
        kind,v,ring=self.current();points=world(self.network,ring);self.table.setRowCount(len(points))
        for i,p in enumerate(points):
            for j in range(2):self.table.setItem(i,j,W.QTableWidgetItem(f'{p[j]:.4f}'))
            handle=scene.addEllipse(-4,-4,8,8,G.QPen(G.QColor('#885511'),1),G.QBrush(G.QColor('#ffcf50')))
            handle.setPos(scene_point(*p));handle.setZValue(20);handle.setData(0,'road_vertex');handle.setData(1,i)
            handle.setFlags(W.QGraphicsItem.ItemIsMovable|W.QGraphicsItem.ItemIsSelectable)
        scene.setSceneRect(9.7*SCALE,-.2*SCALE,7.6*SCALE,4.4*SCALE);self.view.fitInView(scene.sceneRect(),C.Qt.KeepAspectRatio);self.table.blockSignals(False);self.sync=False
    def change_point(self,index,point,refresh=True):
        if not all(math.isfinite(v) for v in point):raise ValueError('Nonfinite vertex')
        kind,v,ring=self.current();origin=self.network['frame']['local_origin_world_m'];q=[float(point[0])-origin[0],float(point[1])-origin[1]]
        if kind=='crosswalks':
            dx,dy=q[0]-ring[index][0],q[1]-ring[index][1]
            for r in [v['polygon_xy_m'],*v['stripe_polygons_xy_m']]:
                for p in r:p[0]+=dx;p[1]+=dy
        else:ring[index]=q
        self.network['status']='user_edited_photo_reference'
        if refresh:self.refresh()
    def table_changed(self,row,col):
        if self.sync:return
        try:
            # Replacing QTableWidgetItems while their setData/cellChanged signal
            # is still on the C++ stack can destroy the active sender.
            self.change_point(row,[float(self.table.item(row,j).text()) for j in (0,1)],refresh=False)
            self.error.clear();self.invalid_input=False
            if self.isVisible():C.QTimer.singleShot(0,self.refresh)
        except ValueError:self.invalid_input=True;self.error.setText('좌표에는 유한한 숫자를 입력하세요.')
    def apply(self):
        if self.invalid_input:self.error.setText('잘못 입력된 좌표를 먼저 수정하세요.');return
        try:validate_network(self.network,self.bounds)
        except (ValueError,KeyError,TypeError) as e:self.error.setText('적용 실패: '+str(e));return
        self.accept()
