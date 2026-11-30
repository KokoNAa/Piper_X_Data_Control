"""Operator annotation of green reference and left placement region; raw images stay unchanged."""
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

from .pea_tasks import validate_region


class RegionCanvas(W.QWidget):
    changed=C.pyqtSignal()
    def __init__(self,pixels,parent=None):
        super().__init__(parent)
        h,w=pixels.shape[:2]
        self.image=G.QImage(pixels.data,w,h,pixels.strides[0],G.QImage.Format_RGB888).copy()
        size=C.QSize(w,h).scaled(900,600,C.Qt.KeepAspectRatio)
        self.setFixedSize(size);self.setMouseTracking(True)
        self.green=None;self.roi=None;self.start=None

    def point(self,event):
        return [min(1.,max(0.,event.pos().x()/self.width())),min(1.,max(0.,event.pos().y()/self.height()))]

    def mousePressEvent(self,event):
        if event.button()!=C.Qt.LeftButton:return
        p=self.point(event)
        if self.green is None:self.green=p
        else:self.start=p;self.roi=None
        self.update();self.changed.emit()

    def mouseMoveEvent(self,event):
        if self.start is None:return
        end=self.point(event)
        self.roi=[min(self.start[0],end[0]),min(self.start[1],end[1]),max(self.start[0],end[0]),max(self.start[1],end[1])]
        self.update()

    def mouseReleaseEvent(self,event):
        if event.button()!=C.Qt.LeftButton or self.start is None:return
        self.mouseMoveEvent(event);self.start=None;self.changed.emit()

    def paintEvent(self,event):
        p=G.QPainter(self);p.drawImage(self.rect(),self.image)
        if self.green is not None:
            x,y=self.green[0]*self.width(),self.green[1]*self.height()
            p.setPen(G.QPen(G.QColor('#00dd55'),3));p.drawEllipse(C.QPointF(x,y),7,7)
            p.drawText(C.QPointF(x+10,y-10),'绿块中心')
        if self.roi:
            x0,y0,x1,y1=self.roi
            rect=C.QRectF(x0*self.width(),y0*self.height(),(x1-x0)*self.width(),(y1-y0)*self.height())
            p.setPen(G.QPen(G.QColor('#ff4444'),3));p.fillRect(rect,G.QColor(255,50,50,45));p.drawRect(rect)

    def region(self,layout):
        return validate_region(dict(coordinate_frame='fixed_rgb_image',green_center_norm=self.green or [],
                                    xyxy_norm=self.roi or [],layout=layout),layout)


class RegionDialog(W.QDialog):
    def __init__(self,pixels,layout,parent=None):
        super().__init__(parent);self.layout_id=layout;self.setWindowTitle('标记绿块中心与红块左侧目标区')
        outer=W.QVBoxLayout(self)
        label=W.QLabel('先单击绿块中心，再在它左侧拖框：框内是红块中心最终应落入的小区域。\n标记只用于人工判定与记录，不写入模型的相机图像。')
        label.setWordWrap(True);outer.addWidget(label)
        self.canvas=RegionCanvas(pixels);outer.addWidget(self.canvas)
        self.message=W.QLabel('请先单击绿块中心');self.message.setWordWrap(True);outer.addWidget(self.message)
        row=W.QHBoxLayout();reset=W.QPushButton('重新标记');reset.clicked.connect(self.reset);row.addWidget(reset)
        self.ok=W.QPushButton('采用目标区');self.ok.clicked.connect(self.accept);self.ok.setEnabled(False);row.addWidget(self.ok)
        cancel=W.QPushButton('取消');cancel.clicked.connect(self.reject);row.addWidget(cancel);outer.addLayout(row)
        self.canvas.changed.connect(self.check)

    def reset(self):
        self.canvas.green=None;self.canvas.roi=None;self.canvas.start=None;self.canvas.update();self.check()

    def check(self):
        try:
            self.canvas.region(self.layout_id)
            self.message.setText('目标区有效；请确认该小区域与当前绿块位置对应。');self.ok.setEnabled(True)
        except ValueError as exc:
            self.message.setText('请在绿块左侧拖框红块中心的目标区' if self.canvas.green is not None and self.canvas.roi is None else str(exc))
            self.ok.setEnabled(False)
