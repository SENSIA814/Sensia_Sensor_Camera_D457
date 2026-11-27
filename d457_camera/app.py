"""Dark native desktop console for the live S600 D457 ROS camera."""
import argparse
from collections import deque
from datetime import datetime
import json
import math
from pathlib import Path
import queue
import sys
import threading
import time

import cv2
import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
from .transport import Transport, ssh_args, DEFAULT_HOST, DEFAULT_USER
from .wire import unpack_zlib

STYLE="""
QWidget {background:#0b101a;color:#d9e3f1;font-family:'Noto Sans CJK SC','DejaVu Sans';font-size:12px;}
QMainWindow {background:#0b101a;}
QLabel {background:transparent;}
QFrame#side,QFrame#card {background:#121c2c;border:1px solid #243148;border-radius:10px;}
QLabel#title {font-size:27px;font-weight:700;color:#f3f7fc;}
QLabel#muted {color:#8194af;}
QLabel#metric {font-size:22px;font-weight:600;color:#62d7e7;}
QPushButton {background:#1a2b41;border:1px solid #30445e;border-radius:6px;padding:8px 12px;}
QPushButton:hover {background:#23405a;border-color:#53bfcf;}
QPushButton:disabled {color:#607089;background:#151e2b;}
QPushButton#primary {background:#146c83;border-color:#2ba5b9;font-weight:600;}
QLineEdit,QSpinBox,QDoubleSpinBox,QComboBox,QPlainTextEdit,QTableWidget {background:#0e1725;border:1px solid #293951;border-radius:5px;padding:4px;selection-background-color:#225677;}
QTabWidget::pane {border:1px solid #243148;border-radius:6px;}
QTabBar::tab {background:#131e2e;padding:10px 17px;color:#8c9eb7;}
QTabBar::tab:selected {background:#20374f;color:#70dbe9;border-bottom:2px solid #61d8e9;}
QHeaderView::section {background:#19283c;color:#adc0d9;border:0;padding:7px;}
QScrollBar:vertical {background:#111c2b;width:10px;}
QScrollBar::handle:vertical {background:#344963;min-height:25px;}
QToolTip {background:#20354d;color:#e5edf8;border:1px solid #42617e;}
"""

class Worker(QtCore.QThread):
    failure=QtCore.pyqtSignal(str)
    def __init__(self,config):
        super().__init__();self.config=config;self.stop_event=threading.Event();self.lock=threading.Lock()
        self.images={};self.cloud=None;self.state={};self.hello={};self.bytes=0;self.last_packet=0.
        self.commands=queue.Queue();self.imu=deque(maxlen=4000);self.error=""

    def run(self):
        transport=Transport(**self.config)
        try:
            transport.connect()
            while not self.stop_event.is_set() and not transport.eof:
                while not self.commands.empty(): transport.send(self.commands.get_nowait())
                for header,payload in transport.poll(.05):
                    now=time.monotonic();kind=header["type"]
                    if kind in ("hello","state"):
                        value=json.loads(unpack_zlib(payload))
                        with self.lock:
                            if kind=="hello": self.hello=value
                            else:
                                self.state=value
                                for name,rows in value.get("imu_batches",{}).items():
                                    self.imu.extend((name,row) for row in rows)
                    elif kind=="image":
                        pixels=cv2.imdecode(np.frombuffer(payload,np.uint8),cv2.IMREAD_UNCHANGED)
                        if pixels is None: raise ValueError("Invalid preview image")
                        with self.lock: self.images[header["topic"]]=(header,pixels,now)
                    elif kind=="cloud":
                        shape=header["shape"]
                        if len(shape)!=2 or shape[1]!=6 or not 0<=shape[0]<=100000:
                            raise ValueError("Invalid cloud dimensions")
                        raw=unpack_zlib(payload)
                        if len(raw)!=shape[0]*24: raise ValueError("Invalid cloud payload")
                        points=np.frombuffer(raw,"<f4").reshape(shape).copy()
                        with self.lock: self.cloud=(header,points,now)
                    self.last_packet=now
                self.bytes=transport.bytes
            if transport.eof and not self.stop_event.is_set():
                raise RuntimeError(transport.error or "S600 connection closed")
        except Exception as exc:
            self.error=str(exc);self.failure.emit(self.error)
        finally: transport.close()

    def take(self):
        with self.lock:
            batches=list(self.imu);self.imu.clear()
            return dict(self.images),self.cloud,dict(self.state),dict(self.hello),batches

class ImageView(QtWidgets.QWidget):
    def __init__(self,title,depth=False):
        super().__init__();self.title=title;self.depth=depth;self.data=None;self.image=None
        self.updated=0.;self.meta={};self.cursor="";self.max_depth=5.
        self.setMinimumSize(260,180);self.setMouseTracking(True)

    def set_frame(self,header,data,received):
        if self.updated==received: return
        self.meta=header;self.data=data;self.updated=received
        if self.depth:
            scale=np.clip(data.astype(np.float32)/(self.max_depth*1000),0,1)
            pixels=cv2.applyColorMap(((1-scale)*255).astype(np.uint8),cv2.COLORMAP_TURBO)
            pixels[data==0]=0
        elif data.ndim==2: pixels=cv2.cvtColor(data,cv2.COLOR_GRAY2BGR)
        else: pixels=data
        rgb=np.ascontiguousarray(pixels[:,:,::-1])
        self.image=QtGui.QImage(rgb.data,rgb.shape[1],rgb.shape[0],rgb.strides[0],QtGui.QImage.Format_RGB888).copy()
        self.update()

    def rect_image(self):
        area=QtCore.QRectF(5,36,self.width()-10,self.height()-62)
        if not self.image: return area
        s=min(area.width()/self.image.width(),area.height()/self.image.height())
        w,h=self.image.width()*s,self.image.height()*s
        return QtCore.QRectF(area.center().x()-w/2,area.center().y()-h/2,w,h)

    def paintEvent(self,_):
        p=QtGui.QPainter(self);p.fillRect(self.rect(),QtGui.QColor("#0a1320"))
        p.fillRect(0,0,self.width(),31,QtGui.QColor("#162237"))
        p.setPen(QtGui.QColor("#b8d0e9"));p.drawText(12,21,self.title)
        stale=time.monotonic()-self.updated>2
        if self.image:
            p.drawImage(self.rect_image(),self.image)
            detail=f'{self.meta["width"]} × {self.meta["height"]}  ·  {self.meta["encoding"]}  ·  #{self.meta["seq"]}'
            if self.cursor: detail+="  ·  "+self.cursor
            p.setPen(QtGui.QColor("#91a9c4"));p.drawText(10,self.height()-9,detail)
        else:
            p.setPen(QtGui.QColor("#617995"));p.drawText(self.rect(),QtCore.Qt.AlignCenter,"等待 S600 实时画面")
        if stale:
            p.setPen(QtGui.QColor("#eda865"));p.drawText(self.width()-96,21,"等待 / 过期")
        else:
            p.setPen(QtGui.QColor("#5cdbc2"));p.drawText(self.width()-52,21,"LIVE")

    def mouseMoveEvent(self,event):
        if self.data is None: return
        r=self.rect_image()
        if r.contains(event.pos()):
            x=min(self.data.shape[1]-1,int((event.x()-r.left())/r.width()*self.data.shape[1]))
            y=min(self.data.shape[0]-1,int((event.y()-r.top())/r.height()*self.data.shape[0]))
            self.cursor=f"({x}, {y})"
            if self.depth:
                mm=int(self.data[y,x]);self.cursor+="  无深度" if mm==0 else f"  {mm/1000:.3f} m"
            self.update()

class CloudView(QtWidgets.QWidget):
    def __init__(self):
        super().__init__();self.points=np.empty((0,6));self.yaw=-.15;self.pitch=-.15;self.zoom=130.
        self.pan=np.array([0.,0.]);self.mouse=None;self.max_range=8.;self.received=0.;self.source_points=0
        self.setMinimumSize(500,350)

    def paintEvent(self,_):
        p=QtGui.QPainter(self);p.fillRect(self.rect(),QtGui.QColor("#08111e"))
        c,s=math.cos(self.yaw),math.sin(self.yaw);cp,sp=math.cos(self.pitch),math.sin(self.pitch)
        rotation=np.array([[c,0,s],[sp*s,cp,-sp*c],[-cp*s,sp,cp*c]])
        center=np.array([self.width()/2,self.height()/2])+self.pan
        def project(v):
            q=np.asarray(v)@rotation.T
            return QtCore.QPointF(center[0]+q[0]*self.zoom,center[1]+q[1]*self.zoom)
        p.setPen(QtGui.QColor("#192c40"))
        for x in range(-5,6): p.drawLine(project([x,1,0]),project([x,1,10]))
        for z in range(11): p.drawLine(project([-5,1,z]),project([5,1,z]))
        data=self.points
        if len(data):
            data=data[np.isfinite(data).all(axis=1)&(np.linalg.norm(data[:,:3],axis=1)<self.max_range)]
            v=data[:,:3]@rotation.T
            px=np.rint(center[0]+v[:,0]*self.zoom).astype(int);py=np.rint(center[1]+v[:,1]*self.zoom).astype(int)
            mask=(px>=0)&(px<self.width())&(py>=0)&(py<self.height())
            order=np.argsort(-v[mask,2])
            px,py=px[mask][order],py[mask][order]
            rgb=np.clip(data[mask,3:][order],0,255).astype(np.uint8)
            canvas=np.zeros((self.height(),self.width(),4),np.uint8)
            canvas[py,px,:3]=rgb;canvas[py,px,3]=255
            for dx,dy in ((1,0),(0,1)):
                xx=np.clip(px+dx,0,self.width()-1);yy=np.clip(py+dy,0,self.height()-1)
                canvas[yy,xx,:3]=rgb;canvas[yy,xx,3]=255
            img=QtGui.QImage(canvas.data,self.width(),self.height(),canvas.strides[0],QtGui.QImage.Format_RGBA8888)
            p.drawImage(0,0,img)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        for v,color,label in [([.5,0,0],"#ff6d81","X 右"),([0,.5,0],"#7cdb94","Y 下"),([0,0,.5],"#64a9ff","Z 前")]:
            p.setPen(QtGui.QPen(QtGui.QColor(color),2));p.drawLine(project([0,0,0]),project(v));p.drawText(project(v),label)
        p.setPen(QtGui.QColor("#94afca"))
        p.drawText(18,27,f"彩色点云  ·  预览 {len(self.points):,} / 原始 {self.source_points:,} 点  ·  单位 m")
        p.drawText(18,self.height()-18,"左键旋转  /  右键平移  /  滚轮缩放  /  双击复位")
        if time.monotonic()-self.received>2:
            p.setPen(QtGui.QColor("#e4a467"));p.drawText(self.rect(),QtCore.Qt.AlignCenter,"等待有效点云")

    def mousePressEvent(self,e): self.mouse=e.pos()
    def mouseReleaseEvent(self,e): self.mouse=None
    def mouseMoveEvent(self,e):
        if self.mouse is None: return
        delta=e.pos()-self.mouse;self.mouse=e.pos()
        if e.buttons()&QtCore.Qt.LeftButton:
            self.yaw+=delta.x()*.008;self.pitch+=delta.y()*.008
        elif e.buttons()&QtCore.Qt.RightButton: self.pan+=np.array([delta.x(),delta.y()])
        self.update()
    def wheelEvent(self,e): self.zoom=np.clip(self.zoom*math.exp(e.angleDelta().y()/1200),10,1200);self.update()
    def mouseDoubleClickEvent(self,e): self.yaw=self.pitch=-.15;self.pan[:]=0;self.zoom=130.;self.update()

class ImuPlot(QtWidgets.QWidget):
    def __init__(self,title,key):
        super().__init__();self.title=title;self.key=key;self.rows=deque(maxlen=2200);self.setMinimumHeight(180)
    def paintEvent(self,_):
        p=QtGui.QPainter(self);p.fillRect(self.rect(),QtGui.QColor("#101b2b"));p.setPen(QtGui.QColor("#bbcee4"));p.drawText(16,23,self.title)
        area=QtCore.QRectF(50,40,self.width()-75,self.height()-65)
        p.setPen(QtGui.QColor("#2c4059"));p.drawRect(area)
        if len(self.rows)<2: return
        data=list(self.rows);end=data[-1][0];data=[r for r in data if r[0]>end-8]
        t=np.array([r[0] for r in data]);y=np.array([r[1] for r in data])
        low,high=float(np.min(y)),float(np.max(y));margin=max(.03,(high-low)*.12);low-=margin;high+=margin
        p.setPen(QtGui.QColor("#90a9c4"));p.drawText(3,48,f"{high:.2f}");p.drawText(3,self.height()-23,f"{low:.2f}")
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        for k,color in enumerate(("#ff8197","#73dfb4","#70b6ff")):
            path=QtGui.QPainterPath()
            for i in range(len(t)):
                x=area.left()+(t[i]-(end-8))/8*area.width();v=area.bottom()-(y[i,k]-low)/(high-low)*area.height()
                path.moveTo(x,v) if i==0 else path.lineTo(x,v)
            p.setPen(QtGui.QPen(QtGui.QColor(color),1.5));p.drawPath(path)
            p.drawText(self.width()-300+100*k,23,f'{"XYZ"[k]} {y[-1,k]:.3f}')

class Window(QtWidgets.QMainWindow):
    def __init__(self,args):
        super().__init__();self.args=args;self.worker=None;self.images={};self.state={};self.hello={};self.cloud=None
        self.param_signature="";self.info_signature="";self.responses=set();self.last_stats=(time.monotonic(),0)
        self.setWindowTitle("D457 · S600 远程相机工作台");self.resize(1450,940)
        root=QtWidgets.QWidget();self.setCentralWidget(root);outer=QtWidgets.QVBoxLayout(root);outer.setContentsMargins(18,14,18,12)
        title=QtWidgets.QHBoxLayout();label=QtWidgets.QLabel("D457  /  SENSOR STUDIO");label.setObjectName("title");title.addWidget(label)
        title.addStretch();self.connection=QtWidgets.QLabel("●  未连接");title.addWidget(self.connection);outer.addLayout(title)
        subtitle=QtWidgets.QLabel("S600 板端采集  ·  RGB / Depth / Stereo IR / Point Cloud / IMU");subtitle.setObjectName("muted");outer.addWidget(subtitle)
        body=QtWidgets.QHBoxLayout();outer.addLayout(body,1)
        side=QtWidgets.QFrame();side.setObjectName("side");side.setFixedWidth(245);sl=QtWidgets.QVBoxLayout(side);sl.setSpacing(10)
        sl.addWidget(QtWidgets.QLabel("连接与采集"));form=QtWidgets.QFormLayout()
        self.host=QtWidgets.QLineEdit(args.host);self.user=QtWidgets.QLineEdit(args.user)
        self.fps=QtWidgets.QSpinBox();self.fps.setRange(1,20);self.fps.setValue(10)
        self.point_limit=QtWidgets.QSpinBox();self.point_limit.setRange(1000,100000);self.point_limit.setSingleStep(5000);self.point_limit.setValue(18000)
        for text,widget in [("S600",self.host),("用户",self.user),("预览 FPS",self.fps),("预览点数",self.point_limit)]:form.addRow(text,widget)
        sl.addLayout(form);self.connect_button=QtWidgets.QPushButton("连接 S600");self.connect_button.setObjectName("primary");self.connect_button.clicked.connect(self.toggle);sl.addWidget(self.connect_button)
        note=QtWidgets.QLabel("预览帧率只控制网络与显示。\n板端 RGB 默认采集 60 FPS。\n断开界面后，板端 ROS 继续运行。");note.setObjectName("muted");note.setWordWrap(True);sl.addWidget(note)
        for text,action in [("启动板端采集","start"),("重启板端采集","restart"),("停止板端采集","stop")]:
            button=QtWidgets.QPushButton(text);button.clicked.connect(lambda _,a=action:self.service(a));sl.addWidget(button)
        sl.addSpacing(12);sl.addWidget(QtWidgets.QLabel("查看与保存"))
        self.depth_max=QtWidgets.QDoubleSpinBox();self.depth_max.setRange(.3,20);self.depth_max.setValue(5);self.depth_max.setSuffix(" m");self.depth_max.valueChanged.connect(self.depth_range)
        df=QtWidgets.QFormLayout();df.addRow("深度色阶上限",self.depth_max);sl.addLayout(df)
        snap=QtWidgets.QPushButton("保存当前快照 / PLY");snap.clicked.connect(self.snapshot);sl.addWidget(snap)
        self.summary=QtWidgets.QLabel("相机信息将在连接后显示");self.summary.setWordWrap(True);self.summary.setObjectName("muted");sl.addWidget(self.summary)
        sl.addStretch();self.bandwidth=QtWidgets.QLabel("网络 —");sl.addWidget(self.bandwidth);body.addWidget(side)
        main=QtWidgets.QVBoxLayout();body.addLayout(main,1)
        metrics=QtWidgets.QHBoxLayout();self.metrics={}
        for key,label in [("color","RGB · FPS"),("depth","深度 · FPS"),("gyro","陀螺仪 · Hz"),("accel","加速度 · Hz")]:
            box=QtWidgets.QFrame();box.setObjectName("card");v=QtWidgets.QVBoxLayout(box);small=QtWidgets.QLabel(label);small.setObjectName("muted");v.addWidget(small)
            value=QtWidgets.QLabel("—");value.setObjectName("metric");v.addWidget(value);self.metrics[key]=value;metrics.addWidget(box)
        main.addLayout(metrics);self.tabs=QtWidgets.QTabWidget();main.addWidget(self.tabs,1)
        overview=QtWidgets.QWidget();grid=QtWidgets.QGridLayout(overview);grid.setSpacing(8)
        self.views={}
        for i,(name,label,depth) in enumerate([("color","RGB 彩色",False),("depth","深度 · 悬停读取距离",True),("infra1","左红外 IR 1",False),("infra2","右红外 IR 2",False)]):
            view=ImageView(label,depth);self.views[name]=view;grid.addWidget(view,i//2,i%2)
        self.tabs.addTab(overview,"画面总览")
        self.cloud_view=CloudView();self.tabs.addTab(self.cloud_view,"3D 彩色点云")
        self.aligned=ImageView("对齐到 RGB 的深度 · 米",True);self.tabs.addTab(self.aligned,"对齐深度")
        imu_widget=QtWidgets.QWidget();il=QtWidgets.QVBoxLayout(imu_widget)
        self.gyro_plot=ImuPlot("陀螺仪 · rad/s","gyro");self.accel_plot=ImuPlot("加速度计 · m/s²","accel")
        il.addWidget(self.gyro_plot);il.addWidget(self.accel_plot)
        self.imu_note=QtWidgets.QLabel("IMU 曲线使用设备消息时间戳。D457 提供角速度与加速度，不提供融合后的定位姿态。");self.imu_note.setWordWrap(True);self.imu_note.setObjectName("muted");il.addWidget(self.imu_note)
        self.tabs.addTab(imu_widget,"IMU 传感器")
        info=QtWidgets.QWidget();ifl=QtWidgets.QVBoxLayout(info)
        self.info_select=QtWidgets.QComboBox();self.info_select.addItems(["实时信息：温度 / 元数据 / 标定 / TF","SDK 全部能力与启动前选项快照","ROS 2 Topics 与接收状态"]);self.info_select.currentIndexChanged.connect(self.update_info)
        ifl.addWidget(self.info_select);self.info=QtWidgets.QPlainTextEdit();self.info.setReadOnly(True);ifl.addWidget(self.info);self.tabs.addTab(info,"设备与全部信息")
        parameters=QtWidgets.QWidget();pl=QtWidgets.QVBoxLayout(parameters)
        self.search=QtWidgets.QLineEdit();self.search.setPlaceholderText("搜索参数，例如 exposure / gain / profile / laser / filter");self.search.textChanged.connect(self.filter_params);pl.addWidget(self.search)
        self.table=QtWidgets.QTableWidget(0,3);self.table.setHorizontalHeaderLabels(["参数","当前值 / 编辑值","说明与范围"])
        self.table.horizontalHeader().setSectionResizeMode(0,QtWidgets.QHeaderView.ResizeToContents);self.table.horizontalHeader().setSectionResizeMode(1,QtWidgets.QHeaderView.Interactive);self.table.setColumnWidth(1,180);self.table.horizontalHeader().setSectionResizeMode(2,QtWidgets.QHeaderView.Stretch);pl.addWidget(self.table)
        actions=QtWidgets.QHBoxLayout();self.persist=QtWidgets.QCheckBox("保存为启动参数");self.persist.setChecked(True);actions.addWidget(self.persist)
        apply=QtWidgets.QPushButton("应用所选参数");apply.clicked.connect(self.apply_parameter);actions.addWidget(apply)
        refresh=QtWidgets.QPushButton("刷新参数");refresh.clicked.connect(lambda:self.command({"op":"refresh"}));actions.addWidget(refresh);pl.addLayout(actions)
        hint=QtWidgets.QLabel('修改“值”后选中该行并应用。布尔值用 true / false；分辨率用 "640,480,60"。更改档位后可重启采集。');hint.setWordWrap(True);hint.setObjectName("muted");pl.addWidget(hint)
        self.tabs.addTab(parameters,"参数调试")
        self.logs=QtWidgets.QPlainTextEdit();self.logs.setReadOnly(True);self.logs.setMaximumBlockCount(1000);self.tabs.addTab(self.logs,"运行日志")
        self.status=QtWidgets.QLabel("就绪 · 等待真实设备数据");self.status.setObjectName("muted");outer.addWidget(self.status)
        self.timer=QtCore.QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(100)
        self.jobs=[]
        if args.connect: QtCore.QTimer.singleShot(300,self.toggle)
        if args.screenshot: QtCore.QTimer.singleShot(int(args.screenshot_after*1000),self.save_screenshot)
        if args.quit_after: QtCore.QTimer.singleShot(int(args.quit_after*1000),self.close)

    def log(self,text): self.logs.appendPlainText(datetime.now().strftime("%H:%M:%S")+"  "+text)
    def toggle(self):
        if self.worker and self.worker.isRunning():
            self.worker.stop_event.set();self.worker.wait(7000);self.connect_button.setText("连接 S600");self.log("远程预览已断开；S600 采集服务保持运行");return
        self.worker=Worker({"host":self.host.text().strip(),"user":self.user.text().strip(),"preview_fps":self.fps.value(),"cloud_points":self.point_limit.value()})
        self.worker.failure.connect(self.failed);self.worker.start();self.connect_button.setText("断开远程预览");self.log("正在连接 S600…")
    def failed(self,message): self.log(message);self.status.setText("连接错误："+message[-200:]);self.connect_button.setText("连接 S600")
    def command(self,data):
        if self.worker and self.worker.isRunning():self.worker.commands.put(data)
        else:self.log("请先连接 S600")
    def service(self,action):
        try: args=ssh_args(self.host.text().strip(),self.user.text().strip())
        except ValueError as exc:self.log(str(exc));return
        process=QtCore.QProcess(self);self.jobs.append(process)
        process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(lambda:self.log(bytes(process.readAllStandardOutput()).decode(errors="replace").strip()))
        process.finished.connect(lambda code,*_:self.log(f"板端采集 {action}："+("完成" if code==0 else f"失败 ({code})")))
        process.start(args[0],args[1:]+[f"sudo -n systemctl {action} d457-camera.service"])
    def depth_range(self,value):
        for view in (self.views["depth"],self.aligned):
            view.max_depth=value
            if view.data is not None:
                updated=view.updated;view.updated=0;view.set_frame(view.meta,view.data,updated)
    def tick(self):
        if not self.worker:return
        images,cloud,state,hello,batches=self.worker.take();self.images=images;self.cloud=cloud;self.state=state;self.hello=hello
        now=time.monotonic();active=self.worker.isRunning() and now-self.worker.last_packet<3
        self.connection.setText("●  S600 已连接" if active else "●  断开 / 等待数据")
        self.connection.setStyleSheet("color:"+("#62d9bb" if active else "#edac70"))
        for topic,(header,data,received) in images.items():
            name=topic.replace("/camera/d457/","").split("/")[0]
            view=self.aligned if name=="aligned_depth_to_color" else self.views.get(name)
            if view:view.set_frame(header,data,received);view.update()
        if cloud:
            header,points,received=cloud;self.cloud_view.points=points;self.cloud_view.received=received;self.cloud_view.source_points=header.get("source_points",len(points));self.cloud_view.update()
        for name,row in batches:
            if name.endswith("gyro/sample"):self.gyro_plot.rows.append((row["stamp"],row["gyro"]))
            if name.endswith("accel/sample"):self.accel_plot.rows.append((row["stamp"],row["accel"]))
        self.gyro_plot.update();self.accel_plot.update()
        rates=state.get("rates",{})
        for key,suffix in [("color","color/image_raw"),("depth","depth/image_rect_raw"),("gyro","gyro/sample"),("accel","accel/sample")]:
            rate=rates.get("/camera/d457/"+suffix,{})
            self.metrics[key].setText(f'{rate["hz"]:.1f}' if active and rate.get("age",99)<2 else "—")
        if now-self.last_stats[0]>=1:
            bandwidth=(self.worker.bytes-self.last_stats[1])/(now-self.last_stats[0])/1e6
            self.bandwidth.setText(f"网络 {bandwidth:.2f} MB/s  ·  预览 {self.fps.value()} FPS")
            self.last_stats=(now,self.worker.bytes)
        info=hello.get("inventory",{}).get("device",{})
        if info:
            self.summary.setText("D457 · USB "+str(info.get("camera_info.usb_type_descriptor","—"))+"\n"+"\n".join(str(info.get("camera_info."+k,"—")) for k in ("name","serial_number","firmware_version"))+"\nROS 2 Jazzy · Domain 99")
        if active:
            self.status.setText(f"板端独立运行  ·  {len(state.get('topics',{}))} 个相机 Topics  ·  点云与图像预览经过限频；板端话题保留采集输出" if rates else "已连接 S600，等待相机话题；请检查 USB 3 连接或启动板端采集")
        for response in state.get("responses",[]):
            key=json.dumps(response,sort_keys=True)
            if key not in self.responses:self.responses.add(key);self.log(response.get("message",key))
        for row in state.get("driver_logs",[]):
            key="driver:"+json.dumps(row,sort_keys=True)
            if key not in self.responses:
                self.responses.add(key);self.log("相机驱动："+row["message"])
        for name,detail in state.get("details",{}).items():
            if name.endswith("/imu_info") and detail.get("data")==[1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,0.] and detail.get("noise_variances")==[0.,0.,0.]:
                self.imu_note.setText("IMU 内参目前为默认值；精密使用前需要标定。曲线为实测角速度和加速度，不是融合后的定位姿态。")
                self.imu_note.setStyleSheet("color:#edac70")
        signature=json.dumps(state.get("parameters",{}),sort_keys=True)
        if signature!=self.param_signature:self.param_signature=signature;self.update_parameters()
        if self.tabs.currentIndex()==4:self.update_info()
    def update_info(self):
        index=self.info_select.currentIndex()
        data=self.state.get("details",{}) if index==0 else self.hello.get("inventory",{}) if index==1 else {"topics":self.state.get("topics",{}),"received":self.state.get("rates",{})}
        scrollbar=self.info.verticalScrollBar();position=scrollbar.value()
        self.info.setPlainText(json.dumps(data,ensure_ascii=False,indent=2));scrollbar.setValue(position)
    def update_parameters(self):
        params=self.state.get("parameters",{});descriptors=self.state.get("descriptors",{})
        self.table.setRowCount(len(params))
        for i,name in enumerate(sorted(params)):
            desc=descriptors.get(name,{})
            text=desc.get("description","")
            ranges=desc.get("integer_range",[])+desc.get("floating_point_range",[])
            if ranges:text+="  "+json.dumps(ranges,ensure_ascii=False)
            if desc.get("read_only"):text="[只读] "+text
            for j,value in enumerate([name,json.dumps(params[name],ensure_ascii=False),text]):
                item=QtWidgets.QTableWidgetItem(value)
                if j!=1 or desc.get("read_only"):item.setFlags(item.flags()&~QtCore.Qt.ItemIsEditable)
                self.table.setItem(i,j,item)
        self.filter_params()
    def filter_params(self):
        term=self.search.text().lower()
        for i in range(self.table.rowCount()):
            name=self.table.item(i,0)
            if name:self.table.setRowHidden(i,term not in name.text().lower())
    def apply_parameter(self):
        row=self.table.currentRow()
        if row<0:self.log("请先选中要应用的参数行");return
        name=self.table.item(row,0).text();text=self.table.item(row,1).text()
        try:value=json.loads(text)
        except ValueError:value=text
        self.command({"op":"set","name":name,"value":value,"persist":self.persist.isChecked()})
        self.log("提交参数："+name+" = "+text)
    def snapshot(self):
        if not self.images:self.log("尚无实时画面，未保存快照");return
        folder=Path(__file__).resolve().parent.parent/"diagnostics/d457/snapshots"/datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        folder.mkdir(parents=True)
        for topic,(header,data,received) in self.images.items():
            name=topic.replace("/camera/d457/","").replace("/","_")
            cv2.imwrite(str(folder/(name+".png")),data)
        if self.cloud:
            points=self.cloud[1]
            with (folder/"preview_cloud.ply").open("w") as f:
                f.write("ply\nformat ascii 1.0\ncomment decimated remote preview, camera optical frame, metres\nelement vertex "+str(len(points))+"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
                np.savetxt(f,points,fmt="%.5f %.5f %.5f %d %d %d")
        (folder/"state.json").write_text(json.dumps(self.state,ensure_ascii=False,indent=2))
        (folder/"inventory.json").write_text(json.dumps(self.hello,ensure_ascii=False,indent=2))
        self.log("已保存："+str(folder))
    def save_screenshot(self):
        path=Path(self.args.screenshot);path.parent.mkdir(parents=True,exist_ok=True);self.grab().save(str(path))
        path.with_suffix(".json").write_text(json.dumps({"images":list(self.images),"cloud_points":len(self.cloud[1]) if self.cloud else 0,"state":self.state},ensure_ascii=False,indent=2))
    def closeEvent(self,event):
        if self.worker and self.worker.isRunning():self.worker.stop_event.set();self.worker.wait(7000)
        if self.worker and self.worker.isRunning():event.ignore();return
        event.accept()

def main():
    parser=argparse.ArgumentParser();parser.add_argument("--host",default=DEFAULT_HOST);parser.add_argument("--user",default=DEFAULT_USER)
    parser.add_argument("--connect",action="store_true");parser.add_argument("--screenshot");parser.add_argument("--screenshot-after",type=float,default=20.);parser.add_argument("--quit-after",type=float,default=0.)
    args=parser.parse_args();app=QtWidgets.QApplication(sys.argv);app.setStyle("Fusion");app.setStyleSheet(STYLE)
    window=Window(args);window.show();sys.exit(app.exec_())

if __name__=="__main__":main()
