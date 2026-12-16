"""Independent offline rover playback, available before a drone mission exists."""
from .qt_compat import C,G,W,button
from .editor_canvas import SCALE,scene_point,draw_network
from .facility import boxes,corners
from .rover import predict,schedule

class RoverPreview(W.QDialog):
    def __init__(self,d,parent=None):
        super().__init__(parent);self.setWindowTitle('로버 주행 미리보기 · 실제 차량 제어 없음');self.resize(1050,670)
        self.rovers=[o for o in d['objects'] if o['kind']=='rover'];self.duration=max(o['start_time']+schedule(o)[1] for o in self.rovers)
        layout=W.QVBoxLayout(self);layout.addWidget(W.QLabel('명목 도로·차체 충돌 검사 통과 / 실제 주행·조향·지도 오차 검증 아님. 모서리는 선분 모델입니다.'))
        self.view=W.QGraphicsView();scene=W.QGraphicsScene(self);self.view.setScene(scene);self.view.setRenderHint(G.QPainter.Antialiasing);layout.addWidget(self.view,1)
        if d.get('road_network'):draw_network(scene,d['road_network'])
        for o in d['objects']:
            if o.get('layer')=='city':
                for b in boxes(o):scene.addPolygon(G.QPolygonF([scene_point(*p) for p in corners(b)[:4,:2]]),G.QPen(G.QColor('#65788a')),G.QBrush(G.QColor(o.get('display_color','#8498af'))))
            if o['kind']=='rover':
                path=G.QPainterPath(scene_point(*o['route'][0]))
                for p in o['route'][1:]:path.lineTo(scene_point(*p))
                scene.addPath(path,G.QPen(G.QColor('#df4593'),2,C.Qt.DashLine))
        self.dots=[]
        for o in self.rovers:
            a,b=o['size'][:2];item=scene.addRect(-b*SCALE/2,-a*SCALE/2,b*SCALE,a*SCALE,G.QPen(G.QColor('#913260'),2),G.QBrush(G.QColor('#ff99c8')));item.setZValue(30);self.dots.append(item)
        scene.setSceneRect(9.7*SCALE,-.2*SCALE,7.6*SCALE,4.4*SCALE)
        self.slider=W.QSlider(C.Qt.Horizontal);self.slider.setRange(0,max(1,round(self.duration*20)));self.slider.valueChanged.connect(self.seek);layout.addWidget(self.slider)
        row=W.QHBoxLayout();self.label=W.QLabel();row.addWidget(self.label);row.addStretch();self.play=button('▶ 재생 / 일시정지',self.toggle);row.addWidget(self.play);row.addWidget(button('처음',lambda:self.slider.setValue(0)));layout.addLayout(row)
        self.timer=C.QTimer(self);self.timer.timeout.connect(self.tick);self.seek(0);C.QTimer.singleShot(0,lambda:self.view.fitInView(scene.sceneRect(),C.Qt.KeepAspectRatio))
    def toggle(self):
        if self.timer.isActive():self.timer.stop()
        else:
            if self.slider.value()==self.slider.maximum():self.slider.setValue(0)
            self.timer.start(50)
    def tick(self):
        if self.slider.value()>=self.slider.maximum():self.timer.stop();return
        self.slider.setValue(self.slider.value()+1)
    def seek(self,value):
        import math
        t=value/20;self.label.setText(f'{t:.2f} / {self.duration:.2f} 초')
        for o,item in zip(self.rovers,self.dots):
            p,yaw=predict(o,t);item.setPos(scene_point(*p[:2]));item.setRotation(-math.degrees(yaw))
    def done(self,result):self.timer.stop();super().done(result)
