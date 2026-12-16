"""Landscape arena canvas. World coordinates are unchanged: screen right=+Y, down=+X."""
import math
import numpy as np
from .qt_compat import C,G,W,event_pos
from .editor_forms import LABELS,COLORS,SCENE_COLORS,object_label
from .model import basis
from .geometry import envelope

SCALE=65.

def scene_point(x,y):return C.QPointF(y*SCALE,x*SCALE)
def world_point(p):return p.y()/SCALE,p.x()/SCALE

class Toolbox(W.QListWidget):
    def __init__(self):
        super().__init__();self.setDragEnabled(True)
        self.setViewMode(W.QListView.IconMode);self.setResizeMode(W.QListView.Adjust);self.setMovement(W.QListView.Static);self.setFlow(W.QListView.LeftToRight);self.setWrapping(True);self.setGridSize(C.QSize(88,60));self.setIconSize(C.QSize(24,24))
        for kind,label in LABELS.items():
            if kind not in ("start","marker","gate","waypoint","rover"):continue
            if kind=='structure':continue  # Imported assemblies are edited/duplicated in place.
            item=W.QListWidgetItem(label);item.setToolTip(label+' · 선택 후 지도 클릭 또는 드래그');item.setData(C.Qt.UserRole,kind);item.setForeground(G.QColor(COLORS[kind]));item.setSizeHint(C.QSize(86,58))
            pix=G.QPixmap(28,28);pix.fill(C.Qt.transparent);painter=G.QPainter(pix);painter.setRenderHint(G.QPainter.Antialiasing);painter.setPen(G.QPen(G.QColor(COLORS[kind]),2));painter.setBrush(G.QColor(COLORS[kind]))
            if kind in ('ring','pillar','waypoint','start'):
                if kind=='ring':painter.setBrush(C.Qt.NoBrush)
                painter.drawEllipse(5,5,18,18)
            elif kind=='wall':painter.drawRoundedRect(3,10,22,8,2,2)
            elif kind=='gate':painter.setBrush(C.Qt.NoBrush);painter.drawRect(5,4,18,20)
            else:painter.drawRoundedRect(5,5,18,18,3,3)
            painter.end();item.setIcon(G.QIcon(pix));self.addItem(item)
    def startDrag(self,actions):
        if not self.currentItem():return
        mime=C.QMimeData();mime.setData('application/x-arena-object',self.currentItem().data(C.Qt.UserRole).encode())
        drag=G.QDrag(self);drag.setMimeData(mime);drag.exec(C.Qt.CopyAction)

class MapView(W.QGraphicsView):
    def __init__(self,editor):
        super().__init__();self.editor=editor;self.setScene(W.QGraphicsScene(self));self.setAcceptDrops(True)
        self.setRenderHint(G.QPainter.Antialiasing);self.setDragMode(W.QGraphicsView.ScrollHandDrag)
        self.setTransformationAnchor(W.QGraphicsView.AnchorUnderMouse);self.setMouseTracking(True)
        self.setBackgroundBrush(G.QColor('#f8fafc'));self.setFrameShape(W.QFrame.NoFrame)
    def wheelEvent(self,event):
        factor=1.15 if event.angleDelta().y()>0 else 1/1.15
        if .05<self.transform().m11()*factor<30:self.scale(factor,factor)
    def dragEnterEvent(self,event):
        if event.mimeData().hasFormat('application/x-arena-object'):event.acceptProposedAction()
    def dragMoveEvent(self,event):
        if event.mimeData().hasFormat('application/x-arena-object'):event.acceptProposedAction()
    def dropEvent(self,event):
        if not event.mimeData().hasFormat('application/x-arena-object'):return
        kind=bytes(event.mimeData().data('application/x-arena-object')).decode()
        if kind not in LABELS:return
        self.editor.add(kind,*world_point(self.mapToScene(event_pos(event))));event.acceptProposedAction()
    def mousePressEvent(self,event):
        if not self.editor.flush_properties():event.ignore();return
        if event.button()==C.Qt.RightButton:
            self.editor.cancel_tool();event.accept();return
        if event.button()==C.Qt.LeftButton and (self.editor.active_tool or self.editor.route_drawing):
            self.editor.canvas_click(*world_point(self.mapToScene(event_pos(event))));event.accept();return
        super().mousePressEvent(event)
    def mouseMoveEvent(self,event):
        x,y=world_point(self.mapToScene(event_pos(event)))
        self.editor.coordinate_label.setText(f'X {x:.2f} m   Y {y:.2f} m')
        super().mouseMoveEvent(event)

class Node(W.QGraphicsPathItem):
    def __init__(self,editor,obj):
        self.editor=editor;self.obj=obj;k=obj['kind'];shape=G.QPainterPath()
        if k=='structure' or (k=='no_fly' and obj.get('yaw',0)):
            from .facility import boxes,corners
            shape.setFillRule(C.Qt.WindingFill)
            for b in boxes(obj):
                pts=corners(b)[:4,:2]-obj['position'][:2]
                polygon=G.QPolygonF([scene_point(*p) for p in pts]);shape.addPolygon(polygon);shape.closeSubpath()
        elif k=='pillar':
            r=obj['radius']*SCALE;shape.addEllipse(C.QPointF(),r,r)
        elif k in ('ring','gate'):
            b=basis(obj)
            if k=='ring':
                # Exact projection of the outer rim into the top-down view.
                theta=np.linspace(0,2*math.pi,65);r=obj['outer_diameter']/2
                pts=[scene_point(*(r*(math.cos(t)*b[1]+math.sin(t)*b[2]))[:2]) for t in theta]
            else:
                w,h=obj['width']/2,obj['height']/2
                pts=[scene_point(*(u*w*b[1]+v*h*b[2])[:2]) for u,v in [(-1,-1),(-1,1),(1,1),(1,-1),(-1,-1)]]
            shape.moveTo(pts[0])
            for p in pts[1:]:shape.lineTo(p)
            stroker=G.QPainterPathStroker();stroker.setWidth(max(5,obj.get('thickness',.1)*SCALE));shape=stroker.createStroke(shape)
        elif k=='wall':
            dx,dy=np.asarray(obj['end'])-np.asarray(obj['position'][:2]);shape.moveTo(0,0);shape.lineTo(scene_point(dx,dy))
            stroke=G.QPainterPathStroker();stroke.setWidth(max(5,obj['thickness']*SCALE));shape=stroke.createStroke(shape)
        elif k in ('no_fly','rover','road'):
            sx,sy=obj['size'][:2];shape.addRoundedRect(-sy*SCALE/2,-sx*SCALE/2,sy*SCALE,sx*SCALE,3,3)
        elif k=='marker':shape.addRect(-6,-6,12,12)
        else:shape.addEllipse(C.QPointF(),7,7)
        # A center handle makes narrow gates and projected rings easy to grab.
        if k in ('ring','gate'):shape.addEllipse(C.QPointF(),5,5)
        super().__init__(shape);self.setPos(scene_point(*obj['position'][:2]));self.setZValue(5)
        color=obj.get('display_color',SCENE_COLORS.get(obj.get('appearance'),COLORS[k]))
        self.setPen(G.QPen(G.QColor(color),2));fill=G.QColor(color);fill.setAlpha(235);self.setBrush(fill)
        if k=='road':
            self.setZValue(-2)
            sx,sy=obj['size'][:2]
            a,b=((-sy*SCALE/2,0),(sy*SCALE/2,0)) if sy>=sx else ((0,-sx*SCALE/2),(0,sx*SCALE/2))
            stripe=W.QGraphicsLineItem(*a,*b,self);stripe.setPen(G.QPen(G.QColor('#f4d867'),1.5,C.Qt.DashLine));stripe.setAcceptedMouseButtons(C.Qt.NoButton)
        self.setFlags(W.QGraphicsItem.ItemIsMovable|W.QGraphicsItem.ItemIsSelectable|W.QGraphicsItem.ItemSendsGeometryChanges)
        if k=='structure':
            movable=obj.get('layer')=='city' or not hasattr(editor,'structure_edit_box') or editor.structure_edit_box.isChecked()
            self.setFlag(W.QGraphicsItem.ItemIsMovable,movable)
            if obj.get('material')=='net':fill.setAlpha(55);self.setBrush(fill)
        self.setToolTip(f"{LABELS[k]} · {obj['id']}"+(f" · 마커 ID {obj['marker_id'] if obj['marker_id'] is not None else '미정'}" if 'marker_id' in obj else '')+'\n클릭: 속성 보기 / 드래그: 이동')
        self.label=W.QGraphicsSimpleTextItem(self.caption(),self);self.label.setPos(10,-23 if obj['kind']!='marker' or next((i for i,s in enumerate(editor.data['sequence']) if s['object']==obj['id']),0)%2==0 else -43);self.label.setFlag(W.QGraphicsItem.ItemIgnoresTransformations);self.label.setAcceptedMouseButtons(C.Qt.NoButton)
        if k in ('gate','marker'):
            order=next((i for i,x in enumerate(editor.data['sequence']) if x['object']==obj['id']),0)
            self.label.setPos(-18,-65 if order%2 else 20)
            self.label.setFont(G.QFont('Sans',9))
        self.label.setVisible(editor.labels_box.isChecked() and (k not in ('wall','road','structure') or obj['id']==editor.selected or obj['id'].startswith('city_B')))
        if k in ('start','marker','ring','gate','rover','waypoint'):
            n=basis(obj)[0] if 'normal' in obj else np.array([math.cos(obj.get('yaw',0)),math.sin(obj.get('yaw',0)),0])
            tip=scene_point(*(n[:2]*.5));arrow=W.QGraphicsLineItem(0,0,tip.x(),tip.y(),self);arrow.setPen(G.QPen(G.QColor(COLORS[k]),2));arrow.setAcceptedMouseButtons(C.Qt.NoButton)
            direction=np.array([tip.x(),tip.y()]);length=np.linalg.norm(direction)
            if length>1:
                u=direction/length;v=np.array([-u[1],u[0]]);corners=[direction,direction-u*9+v*4,direction-u*9-v*4]
                head=W.QGraphicsPolygonItem(G.QPolygonF([C.QPointF(*p) for p in corners]),self);head.setBrush(G.QColor(COLORS[k]));head.setPen(G.QPen(C.Qt.NoPen));head.setAcceptedMouseButtons(C.Qt.NoButton)
        if editor.clearance_box.isChecked() and k in ('pillar','wall','ring','gate','no_fly'):
            stroke=G.QPainterPathStroker();stroke.setWidth(2*(envelope(editor.data)+obj.get('clearance',0))*SCALE)
            halo=W.QGraphicsPathItem(stroke.createStroke(shape),self);halo.setPen(G.QPen(G.QColor('#e6ad52'),1,C.Qt.DashLine));halo.setAcceptedMouseButtons(C.Qt.NoButton);halo.setZValue(-1)
        if obj['id']==editor.selected:self.setSelected(True)
    def caption(self):
        seq=self.editor.data['sequence'];index=next((i+1 for i,x in enumerate(seq) if x['object']==self.obj['id']),None)
        label=object_label(self.obj)
        if self.obj['kind']=='gate':
            if self.obj.get('mission_transition')=='M1_M2':return 'M1→M2\n개구부'
            mid=self.obj.get('marker_id','?');direction='↓' if self.obj.get('marker_offset_local',[0,0,1])[2]>0 else '↑'
            return f'ID {mid} {direction}\nz={self.obj["position"][2]:.2f}'
        if self.obj['kind']=='structure' and self.obj.get('layer')=='city':label=self.obj['id'].replace('city_','')
        if 'marker_id' in self.obj:label+=f" [ID {self.obj['marker_id']}]" if self.obj['marker_id'] is not None else ' [?]' 
        return f'{index}. {label}' if index else label
    def mousePressEvent(self,event):
        if not self.editor.select(self.obj):event.ignore();return
        super().mousePressEvent(event)
    def mouseReleaseEvent(self,event):
        super().mouseReleaseEvent(event)
        x,y=world_point(self.pos());old=self.obj['position']
        if abs(x-old[0])+abs(y-old[1])>1e-6:
            # Defer scene replacement until Qt finishes dispatching this event.
            name=self.obj['id'];C.QTimer.singleShot(0,lambda:self.editor.move_object(name,x,y))

def draw_network(scene,n):
    from .road_network import surfaces,world
    for outer,holes,color in surfaces(n):
        shape=G.QPainterPath();shape.setFillRule(C.Qt.OddEvenFill)
        for ring in [outer,*holes]:
            shape.addPolygon(G.QPolygonF([scene_point(*p) for p in world(n,ring)]));shape.closeSubpath()
        item=scene.addPath(shape,G.QPen(C.Qt.NoPen),G.QBrush(G.QColor(color)));item.setZValue(-5);item.setAcceptedMouseButtons(C.Qt.NoButton)
    for v in n.get('curb_markings',[]):
        pts=world(n,v['polyline_xy_m']);shape=G.QPainterPath(scene_point(*pts[0]))
        for p in pts[1:]:shape.lineTo(scene_point(*p))
        if v.get('closed'):shape.closeSubpath()
        item=scene.addPath(shape,G.QPen(G.QColor(v['color']),v['stroke_width_m']*SCALE));item.setZValue(-4);item.setAcceptedMouseButtons(C.Qt.NoButton)
