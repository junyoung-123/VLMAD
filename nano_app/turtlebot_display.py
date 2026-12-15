#!/usr/bin/env python3
import base64,io,json,sys,time,os
from pathlib import Path
import requests,zmq
from PIL import Image
from PyQt5.QtCore import Qt,QThread,pyqtSignal,QTimer
from PyQt5.QtGui import QImage,QPixmap,QKeySequence,QPainter,QColor
from PyQt5.QtWidgets import QApplication,QWidget,QLabel,QHBoxLayout,QVBoxLayout,QTextEdit,QPushButton,QSizePolicy,QScrollArea,QFrame,QShortcut,QDialog

from on_demand_voxel import scene as vfm_scene, render as render_bev
from command_pipeline import Pipeline,is_stop_command
from auto_planner import plan as auto_plan
from auto_motion import run_autonomy

ROOT=Path(__file__).resolve().parent
DATA=ROOT/"data"
MODEL="http://127.0.0.1:8088/v1/chat/completions"
CONTROL_MODE=os.environ.get("TURTLEBOT_CONTROL_MODE","manual_only").lower()
MANUAL_ONLY=(CONTROL_MODE=="manual_only")
SEPARATED=(CONTROL_MODE=="separated")

def to_qimage(jpg,maxw=640):
    im=Image.open(io.BytesIO(jpg)).convert("RGB")
    if im.width>maxw:
        nh=max(1,round(im.height*maxw/im.width)); im=im.resize((maxw,nh),Image.Resampling.BILINEAR)
    w,h=im.size
    return QImage(im.tobytes(),w,h,w*3,QImage.Format_RGB888).copy()

class StableImageCanvas(QWidget):
    """Buffered frame canvas: scale on frame/resize, never inside repaint."""
    def __init__(self, text=''):
        super().__init__()
        self.frame=QImage()
        self.message=text
        self._scaled=QImage()
        self._cached_size=None
        self.offline=False
        self.setMinimumSize(1,1)
        self.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Expanding)
        self.setAttribute(Qt.WA_OpaquePaintEvent, True)

    def _refresh_scaled(self):
        size=self.size()
        if size.width()<=0 or size.height()<=0 or self.frame.isNull():
            self._scaled=QImage()
        else:
            self._scaled=self.frame.scaled(size,Qt.KeepAspectRatio,Qt.SmoothTransformation)
        self._cached_size=size

    def setImage(self,img):
        if img is None or img.isNull():return
        self.frame=img.copy()
        self._refresh_scaled()
        self.update()

    def setText(self,text):
        self.message=text
        self.frame=QImage()
        self._scaled=QImage()
        self.update()

    def setOffline(self,offline):
        offline=bool(offline)
        if self.offline!=offline:
            self.offline=offline
            self.update()

    def resizeEvent(self,event):
        self._refresh_scaled()
        super().resizeEvent(event)

    def pixmap(self):
        return None if self.frame.isNull() else QPixmap.fromImage(self.frame)

    def paintEvent(self,event):
        if self._cached_size!=self.size():
            self._refresh_scaled()
        painter=QPainter(self)
        painter.fillRect(self.rect(),QColor(8,8,8))
        if self._scaled.isNull():
            painter.setPen(QColor(215,215,215))
            painter.drawText(self.rect(),Qt.AlignCenter|Qt.TextWordWrap,self.message)
        else:
            painter.drawImage((self.width()-self._scaled.width())//2,
                              (self.height()-self._scaled.height())//2,self._scaled)
        if self.offline:
            painter.fillRect(self.rect(),QColor(0,0,0,190))
            painter.setPen(QColor(255,190,190))
            painter.drawText(self.rect(),Qt.AlignCenter|Qt.TextWordWrap,
                             "카메라 연결 끊김\n마지막 영상 (실시간 아님)")
        painter.end()

class MapCanvas(StableImageCanvas):
    """2026-11-12: office map from orange_office_sfm_3DGS.ply + robot pose arrow (data/map_pose.json).
    Tap-and-drag on the map = manual pose hint (position, then drag toward the robot heading). Display only."""
    SCALE=2
    def __init__(self,text=''):
        super().__init__(text)
        import numpy as _np
        md=ROOT/'office_map'
        meta=_np.load(md/'office_map_loc.npz')
        self.res=float(meta['res']);self.org=meta['origin'];self.mh,self.mw=meta['occ'].shape
        base=QImage(str(md/'office_plan_clean.png'))
        self.base=base.scaled(base.width()*self.SCALE,base.height()*self.SCALE,Qt.IgnoreAspectRatio,Qt.SmoothTransformation)
        self.state={};self._press=None;self._drag=None
        self.refresh()
    def to_px(self,x,y):
        return ((x-self.org[0])/self.res*self.SCALE,(self.mh-1-(y-self.org[1])/self.res)*self.SCALE)
    def to_map(self,px,py):
        return (self.org[0]+px/self.SCALE*self.res,self.org[1]+(self.mh-1-py/self.SCALE)*self.res)
    def _arrow(self,p,x,y,yaw,color,dashed=False):
        import math
        from PyQt5.QtGui import QPen,QPolygonF,QBrush
        from PyQt5.QtCore import QPointF
        cx,cy=self.to_px(x,y);L=0.45/self.res*self.SCALE;r=0.171/self.res*self.SCALE
        dx,dy=math.cos(yaw),-math.sin(yaw)
        pen=QPen(color,3);pen.setStyle(Qt.DashLine if dashed else Qt.SolidLine);p.setPen(pen)
        p.setBrush(QBrush(QColor(color.red(),color.green(),color.blue(),70)));p.drawEllipse(QPointF(cx,cy),r,r)
        tip=QPointF(cx+dx*L,cy+dy*L);p.drawLine(QPointF(cx,cy),tip)
        nx,ny=-dy,dx;h=0.16/self.res*self.SCALE
        p.setBrush(QBrush(color))
        p.drawPolygon(QPolygonF([tip,QPointF(tip.x()-dx*h+nx*h*0.6,tip.y()-dy*h+ny*h*0.6),QPointF(tip.x()-dx*h-nx*h*0.6,tip.y()-dy*h-ny*h*0.6)]))
    def refresh(self):
        try:self.state=json.loads((DATA/'map_pose.json').read_text())
        except Exception:self.state={}
        img=self.base.copy();p=QPainter(img);p.setRenderHint(QPainter.Antialiasing)
        st=self.state;fresh=time.time()-float(st.get('updated_at',0))<5
        if fresh and st.get('localized') and 'x' in st:
            self._arrow(p,st['x'],st['y'],st['yaw'],QColor(70,230,120))
        g=getattr(self,'goal',None)
        if g:
            from PyQt5.QtCore import QPointF
            from PyQt5.QtGui import QPen
            pts=[QPointF(*self.to_px(x,y)) for x,y in (getattr(self,'path',None) or [])]
            if pts and fresh and st.get('localized'):
                pen=QPen(QColor(255,215,80),2);pen.setStyle(Qt.DashLine);p.setPen(pen)
                prev=QPointF(*self.to_px(st['x'],st['y']))
                for q in pts:p.drawLine(prev,q);prev=q
            gx,gy=self.to_px(*g);p.setPen(QPen(QColor(255,255,255),2));p.setBrush(QColor(235,40,40))
            p.drawEllipse(QPointF(gx,gy),10,10)
        if self._drag:
            (ax,ay),(bx,by)=self._drag
            import math
            if math.hypot(bx-ax,by-ay)>4:
                x,y=self.to_map(ax,ay);self._arrow(p,x,y,math.atan2(-(by-ay),bx-ax),QColor(90,170,255))
        p.setPen(QColor(230,230,230));p.drawText(12,24,"격자 1칸 ≈ 0.88 m (LiDAR 지도로 축척 보정)")
        p.end();self.setImage(img)
        return st if fresh else {}
    def _img_pos(self,ev):
        if self._scaled.isNull():return None
        ox=(self.width()-self._scaled.width())/2;oy=(self.height()-self._scaled.height())/2
        f=self.frame.width()/self._scaled.width()
        return ((ev.x()-ox)*f,(ev.y()-oy)*f)
    def mousePressEvent(self,ev):
        self._press=self._img_pos(ev);self._drag=(self._press,self._press) if self._press else None
    def mouseMoveEvent(self,ev):
        if self._press:self._drag=(self._press,self._img_pos(ev));self.refresh()
    def mouseReleaseEvent(self,ev):
        import math
        a=self._press;b=self._img_pos(ev);self._press=None;self._drag=None
        if a and b and math.hypot(b[0]-a[0],b[1]-a[1])<15:
            if getattr(self,'on_goal',None):self.on_goal(*self.to_map(*a))
            self.refresh();return
        if not a or not b:self.refresh();return
        x,y=self.to_map(*a);yaw=math.atan2(-(b[1]-a[1]),b[0]-a[0])
        (DATA/'map_pose_hint.json').write_text(json.dumps({'x':x,'y':y,'yaw':yaw,'k':1.0,'set_at':time.time()}))
        self.refresh()

class LiveFrames(QThread):
    ready=pyqtSignal(object,object,str)
    def __init__(self):
        super().__init__(); self.running=True
    def run(self):
        cam=vox=None; last_emit=0.; last_cam=0; last_sem=0; last_rx=time.monotonic(); last_warning=0.
        cam_path=DATA/"camera_latest.jpg"
        sem=DATA/"semantic_voxel_latest.jpg"
        while self.running:
            try:
                try:
                    mt=cam_path.stat().st_mtime_ns
                    if mt!=last_cam:
                        cam=to_qimage(cam_path.read_bytes(),640); last_cam=mt; last_rx=time.monotonic() if time.time()-cam_path.stat().st_mtime<3 else time.monotonic()-30.
                except Exception:
                    pass
                try:
                    mt=sem.stat().st_mtime_ns
                    if mt!=last_sem:
                        last_sem=mt
                        # An old JPEG must not be displayed as a current VFM.
                        if time.time()-sem.stat().st_mtime<30:
                            vox=to_qimage(sem.read_bytes(),960)
                except Exception:
                    pass
                now=time.monotonic()
                if now-last_emit>=.25 and (cam is not None or vox is not None):
                    self.ready.emit(cam,vox,f"OAK-D LIVE · age {now-last_rx:.2f}s")
                    cam=vox=None; last_emit=now
                age=time.time()-cam_path.stat().st_mtime if cam_path.exists() else 999.
                if age>5 and now-last_warning>1:
                    self.ready.emit(None,None,f"CAMERA OFFLINE · last frame {age:.0f}s ago")
                    last_warning=now
                time.sleep(.03)
            except Exception:
                time.sleep(.1)
    def stop(self): self.running=False

import re as _re_q
def looks_like_question(text):
    """Same question gate as command_pipeline (questions never become motions)."""
    t=str(text)
    return bool(_re_q.search(r"뭐|무엇|무슨|몇|얼마|어디|어딨|어때|어떤|어떻게|누구|있어\s*\?|있니|있나요?\??$|보여\s*\?|\?$|^(?:what|where|how|is|are|do|does|can)\b",t,_re_q.I)) \
        and not _re_q.search(r"찾아|찾고|가\s*(?:줘|봐|볼래)|이동|돌아|멈춰|정지",t)

class VQA(QThread):
    ready=pyqtSignal(str)
    def __init__(self,text): super().__init__(); self.text=text
    def run(self):
        try:
            from vision_qa import answer
            result=answer(self.text)
            self.ready.emit("촬영 시점의 RGB 영상 답변:\n"+result["answer"])
        except Exception as e:
            self.ready.emit("VQA 확인 실패: "+str(e))

class Command(QThread):
    ready=pyqtSignal(object)
    progress=pyqtSignal(str)
    def __init__(self,pipeline,text): super().__init__(); self.pipeline=pipeline; self.text=text
    def run(self):
        self.pipeline.progress=self.progress.emit
        try:self.ready.emit(self.pipeline.handle(self.text))
        except Exception as e:self.ready.emit({"reply":"명령 처리 오류: "+str(e),"executed":False})
        finally:self.pipeline.progress=None

class StopWorker(QThread):
    ready=pyqtSignal(str)
    def __init__(self,pipeline):super().__init__();self.pipeline=pipeline
    def run(self):
        try:
            response=self.pipeline._request({'action':'stop'},False)
            self.ready.emit('긴급 정지 요청: '+str(response.get('message',response.get('status'))))
        except Exception as e:self.ready.emit('정지 요청 실패: '+str(e))

class Auto(QThread):
    ready=pyqtSignal(str)
    def __init__(self,pipeline,text):
        super().__init__();self.pipeline=pipeline;self.text=text
    def run(self):
        try:
            if SEPARATED:self.ready.emit(run_autonomy(self.text,self.pipeline))
            else:self.ready.emit(auto_plan(self.text))
        except Exception as e:self.ready.emit("자율주행 오류: "+str(e))

class MapGo(QThread):
    ready=pyqtSignal(str);progress=pyqtSignal(str);path=pyqtSignal(object)
    def __init__(self,pipeline,goal):super().__init__();self.pipeline=pipeline;self.goal=goal
    def run(self):
        try:
            import map_goto
            self.pipeline.on_path=self.path.emit
            ok,log=map_goto.run(self.goal,self.pipeline,self.progress.emit)
            self.ready.emit(("지도 목표 도착" if ok else "지도 이동 중단")+"\n"+"\n".join(log))
        except Exception as e:
            try:self.pipeline._request({"action":"halt"},False)
            except Exception:pass
            self.ready.emit("지도 이동 오류: "+str(e))

class RelocTask(QThread):
    ready=pyqtSignal(str);progress=pyqtSignal(str)
    def __init__(self,pipeline):super().__init__();self.pipeline=pipeline
    def run(self):
        try:
            import map_goto
            ok,log=map_goto.localize_by_rotation(self.pipeline,self.progress.emit)
            self.ready.emit(("위치 확정" if ok else "위치 미확정")+"\n"+"\n".join(log))
        except Exception as e:
            try:self.pipeline._request({"action":"halt"},False)
            except Exception:pass
            self.ready.emit("재위치 추정 오류: "+str(e))

class DockGo(QThread):
    ready=pyqtSignal(str);progress=pyqtSignal(str);path=pyqtSignal(object)
    def __init__(self,pipeline):super().__init__();self.pipeline=pipeline
    def run(self):
        try:
            import map_goto
            self.pipeline.on_path=self.path.emit
            ok,log=map_goto.dock_go(self.pipeline,self.progress.emit)
            self.ready.emit(("도킹 완료" if ok else "도킹 중단")+"\n"+"\n".join(log))
        except Exception as e:
            try:self.pipeline._request({"action":"halt"},False)
            except Exception:pass
            self.ready.emit("도킹 오류: "+str(e))

class LinkTask(QThread):
    ready=pyqtSignal(bool,str)
    def __init__(self,what):super().__init__();self.what=what
    def run(self):
        try:
            import robot_link
            ok,msg=(robot_link.connect() if self.what=="connect" else robot_link.disconnect())
            self.ready.emit(ok,msg)
        except Exception as e:self.ready.emit(False,"연결 제어 오류: "+str(e))

class ModeSwitch(QThread):
    ready=pyqtSignal(object)
    def __init__(self,pipeline,target):
        super().__init__();self.pipeline=pipeline;self.target=target
    def run(self):
        try:self.ready.emit(self.pipeline._request(
            {"action":"select_mode","mode":self.target},False))
        except Exception as e:self.ready.emit({"ok":False,"message":str(e)})

class Composer(QTextEdit):
    send=pyqtSignal()
    # 2026-11-10: ↑/↓ recall previously sent commands (persisted in chat_history.json).
    HISTORY_FILE=Path(__file__).resolve().parent/"chat_history.json"
    def __init__(self,*a,**k):
        super().__init__(*a,**k)
        try:self.history=[str(x) for x in json.loads(self.HISTORY_FILE.read_text())][-200:]
        except (OSError,ValueError,TypeError):self.history=[]
        self.hpos=None;self.draft=""
    def remember(self,text):
        text=str(text).strip()
        if not text:return
        if not self.history or self.history[-1]!=text:self.history.append(text)
        self.history=self.history[-200:];self.hpos=None
        try:self.HISTORY_FILE.write_text(json.dumps(self.history,ensure_ascii=False))
        except OSError:pass
    def last(self):return self.history[-1] if self.history else None
    def _show(self,text):
        self.setPlainText(text);c=self.textCursor();c.movePosition(c.End);self.setTextCursor(c)
    def keyPressEvent(self,e):
        if e.key() in (Qt.Key_Return,Qt.Key_Enter) and not (e.modifiers()&Qt.ShiftModifier):
            self.send.emit(); return
        if e.key()==Qt.Key_Up and self.history and (self.hpos is not None or "\n" not in self.toPlainText()):
            if self.hpos is None:self.draft=self.toPlainText();self.hpos=len(self.history)
            self.hpos=max(0,self.hpos-1);self._show(self.history[self.hpos]);return
        if e.key()==Qt.Key_Down and self.hpos is not None:
            self.hpos+=1
            if self.hpos>=len(self.history):self.hpos=None;self._show(self.draft)
            else:self._show(self.history[self.hpos])
            return
        super().keyPressEvent(e)

class Panel(QWidget):
    def __init__(self):
        super().__init__()
        self.mode="joystick" if SEPARATED else "control"
        self.pipeline=Pipeline(); self.task=None
        self.mode_task=None
        self.motor_mode_ready=False
        self.setWindowTitle("TurtleBot Nano VLM"); self.setWindowFlags(Qt.Window | Qt.WindowMinMaxButtonsHint | Qt.WindowCloseButtonHint); self.resize(1280,720)
        self.setStyleSheet('''
        QWidget{background:#151515;color:#ededed;font-family:"Noto Sans CJK KR";font-size:22px;}
        QLabel{background:transparent;} QPushButton{background:#2d2d2d;border:1px solid #454545;border-radius:15px;padding:8px 18px;}
        QPushButton:hover{background:#3b3b3b;} QPushButton[active="true"]{background:#ececec;color:#151515;font-weight:600;}
        QScrollArea{border:0;} QTextEdit{background:#2d2d2d;border:0;padding:8px;}
        ''')
        root=QVBoxLayout(self); root.setContentsMargins(20,12,20,12); root.setSpacing(8)
        head=QHBoxLayout(); title=QLabel("TurtleBot · Nano VLM"); title.setStyleSheet("font-size:30px;font-weight:700;")
        head.addWidget(title); head.addStretch(); self.live=QLabel("● waiting"); self.live.setStyleSheet("color:#8addbc;font-size:20px;"); head.addWidget(self.live)
        self.battery_label=QLabel("배터리 --"); self.battery_label.setStyleSheet("color:#999;font-size:20px;margin-left:18px;"); head.addWidget(self.battery_label)
        # 2026-11-12: robot chat-link buttons (connect = restart robot gateway; disconnect = stock joystick only)
        self.link_on=QPushButton("로봇 연결");self.link_off=QPushButton("연결 해제")
        for b in (self.link_on,self.link_off):b.setStyleSheet("font-size:18px;padding:4px 14px;margin-left:10px;");head.addWidget(b)
        self.link_on.clicked.connect(lambda:self.robot_link("connect"));self.link_off.clicked.connect(lambda:self.robot_link("disconnect"))
        root.addLayout(head)
        self.esc_shortcut=QShortcut(QKeySequence(Qt.Key_Escape),self)
        self.esc_shortcut.setContext(Qt.ApplicationShortcut)
        self.esc_shortcut.activated.connect(self.showNormal)
        self.fullscreen_shortcut=QShortcut(QKeySequence("F11"),self)
        self.fullscreen_shortcut.setContext(Qt.ApplicationShortcut)
        self.fullscreen_shortcut.activated.connect(self.toggle_fullscreen)

        top=QHBoxLayout();top.setSpacing(10)
        self.cam=StableImageCanvas("카메라 연결 대기")
        try:
            self.vox=MapCanvas("사무실 지도 로딩 중")
        except Exception as _e:
            self.vox=StableImageCanvas("사무실 지도 로드 실패: "+str(_e))
        import subprocess as _sp
        _vfm_on=_sp.run(["systemctl","--user","is-enabled","nano-semantic-vfm.service"],capture_output=True,text=True).stdout.strip()=="enabled"
        self.vox_info=QLabel("VFM 백그라운드 추론 중 · 실제 위치 보정 미검증" if _vfm_on else
                             "VFM 꺼짐 (Qwen3-VL-4B 메모리 확보) · 켜기: systemctl --user enable --now nano-semantic-vfm")
        self.vox_info.setStyleSheet("color:#aaa;font-size:17px;border:0;")
        self.vox_info.setWordWrap(True)
        for name,canvas in (("TurtleBot Camera",self.cam),("Office Map · 로봇 위치",self.vox)):
            box=QFrame()
            box.setStyleSheet("QFrame{background:#202020;border:1px solid #333;border-radius:12px;}")
            col=QVBoxLayout(box);col.setContentsMargins(7,7,7,7)
            heading=QLabel(name);heading.setStyleSheet("font-size:20px;color:#aaa;border:0;")
            col.addWidget(heading)
            col.addWidget(canvas,1)
            if canvas is self.vox:
                col.addWidget(self.vox_info)
                # 2026-11-12: VFM voxel button removed (panel is the office map now); request_voxel kept unused.
            top.addWidget(box,1)
        root.addLayout(top,5)

        modes=QHBoxLayout(); modes.addStretch(); self.mode_buttons={}
        # 2026-11-12: two modes only — Chat (motion commands + camera questions in one conversation) and AD (map autonomy)
        options=(("control","Chat"),("auto","AD"))
        for key,text in options:
            b=QPushButton(text); b.clicked.connect(lambda checked=False,k=key:self.set_mode(k)); self.mode_buttons[key]=b; modes.addWidget(b)
        modes.addStretch(); root.addLayout(modes)

        self.scroll=QScrollArea(); self.scroll.setWidgetResizable(True)
        self.conv=QWidget(); self.messages=QVBoxLayout(self.conv); self.messages.setContentsMargins(80,4,80,4); self.messages.setSpacing(10); self.messages.addStretch()
        self.scroll.setWidget(self.conv); root.addWidget(self.scroll,4)
        # 2026-11-10: follow new/updated messages (progress text grows the bubble) unless the user scrolled up.
        sb=self.scroll.verticalScrollBar();self._follow=True
        sb.valueChanged.connect(lambda v,sb=sb:setattr(self,'_follow',v>=sb.maximum()-60))
        sb.rangeChanged.connect(lambda lo,hi,sb=sb:self._follow and sb.setValue(hi))

        compose=QFrame(); compose.setStyleSheet("QFrame{background:#2d2d2d;border:1px solid #444;border-radius:18px;}")
        c=QHBoxLayout(compose); c.setContentsMargins(14,6,8,6)
        self.input=Composer(); self.input.setAcceptRichText(False); self.input.setFixedHeight(62); self.input.send.connect(self.submit); c.addWidget(self.input,1)
        send=QPushButton("전송"); send.clicked.connect(self.submit); c.addWidget(send)
        again=QPushButton("↻ 다시"); again.setToolTip("마지막 명령을 그대로 다시 보냅니다 (↑/↓: 이전 명령 불러오기)")
        again.clicked.connect(lambda:(self.input.setPlainText("다시"),self.submit())); c.addWidget(again)
        # 2026-11-12: in VLM 자율주행 mode the chat box is replaced by a relocalisation button
        self.reloc_button=QPushButton("📍 재위치 추정");self.reloc_button.setFixedHeight(62)   # same height as the chat input
        self.reloc_button.setToolTip("현재 LiDAR 스캔으로 지도 위 로봇 위치를 처음부터 다시 찾습니다 (로봇은 움직이지 않음)")
        self.reloc_button.clicked.connect(self.relocalize);self.reloc_button.hide();c.addWidget(self.reloc_button,1)
        # 2026-11-12: AD 도킹 button — drive on the map to the front of the dock and dock
        self.dock_button=QPushButton("🔌 도킹");self.dock_button.setFixedHeight(62)
        self.dock_button.setToolTip("지도로 도크 앞 0.7 m까지 이동한 뒤 도킹합니다 (즉시 정지로 취소)")
        self.dock_button.clicked.connect(self.dock_go);self.dock_button.hide();c.addWidget(self.dock_button,1)
        self.chat_widgets=(self.input,send,again)
        emergency=QPushButton("즉시 정지")
        emergency.setStyleSheet("background:#84292d;color:white;font-weight:bold;")
        emergency.clicked.connect(self.emergency_stop)
        if MANUAL_ONLY:
            emergency.setText("자동 제어 분리됨")
            emergency.setEnabled(False)
            emergency.setToolTip("순정 PS4 조이스틱 운전만 사용 중. 정지는 L1을 놓거나 로봇 하드웨어 E-STOP 사용.")
        c.addWidget(emergency)
        root.addWidget(compose)
        self.footer=QLabel(); self.footer.setAlignment(Qt.AlignCenter); self.footer.setStyleSheet("font-size:17px;color:#999;"); root.addWidget(self.footer); self.footer.hide()

        self.frames=LiveFrames(); self.frames.ready.connect(self.on_frames); self.frames.start()
        if isinstance(self.vox,MapCanvas):
            self.vox_info.setText("지도 위치 추정 대기 · 지도를 눌러 끌면 로봇 위치/방향을 직접 지정")
            self.map_timer=QTimer(self);self.map_timer.timeout.connect(self.update_map);self.map_timer.start(500)
            self.vox.on_goal=self.map_goal
        self.set_mode("control")
        self.input.setFocus()

    def to_window_mode(self):
        if self.isFullScreen() or self.isMaximized():
            self.showNormal()
            screen=QApplication.primaryScreen().availableGeometry()
            self.resize(min(1280,int(screen.width()*.85)),min(720,int(screen.height()*.85)))
            self.move(screen.x()+max(0,(screen.width()-self.width())//2),screen.y()+max(0,(screen.height()-self.height())//2))

    def toggle_maximize(self):
        if self.isFullScreen():
            self.to_window_mode()
        elif self.isMaximized():
            self.showNormal()
        else:
            self.showMaximized()

    def toggle_fullscreen(self):
        if self.isFullScreen():
            self.to_window_mode()
        else:
            self.showFullScreen()

    def set_mode(self,m):
        # Tabs choose context, never arm/disarm the drive. Joystick, LiDAR
        # and the sole motor-publishing gateway enforce motion safety.
        self.mode=m
        self.motor_mode_ready=True
        for k,b in self.mode_buttons.items():
            b.setProperty("active",k==m)
            b.style().unpolish(b)
            b.style().polish(b)
        self.input.setPlaceholderText("")
        auto=(m=="auto")
        for w in getattr(self,"chat_widgets",()):w.setVisible(not auto)
        if getattr(self,"reloc_button",None) is not None:self.reloc_button.setVisible(auto)
        if getattr(self,"dock_button",None) is not None:self.dock_button.setVisible(auto)
        if not auto:self.input.setFocus()

    def mode_selected(self,chosen,result):
        if chosen!=self.mode:return
        ok=bool(result.get("ok"))
        expected={"joystick":"joystick","vqa":"joystick","control":"chat","auto":"auto"}[chosen]
        if ok and result.get("mode")==expected:
            self.motor_mode_ready=True
            if chosen in ("control","auto"):
                self.bubble("assistant","모드",f"{expected} 모드 선택 완료. "
                            "명령을 보내기 전 주변 안전을 확인하세요.")
        else:
            self.motor_mode_ready=(chosen in ("joystick","vqa"))
            self.bubble("assistant","모드",
                        "제어 모드 선택 실패: "+str(result.get("message","응답 없음")))

    def bubble(self,role,title,text):
        row=QWidget(); lay=QHBoxLayout(row); lay.setContentsMargins(0,0,0,0)
        box=QFrame(); box.setMaximumWidth(1200); box.setStyleSheet("QFrame{background:"+("#303030" if role=="user" else "#1b1b1b")+";border:0;border-radius:15px;}")
        col=QVBoxLayout(box); name=QLabel(title); name.setStyleSheet("font-size:17px;color:#999;font-weight:600;"); col.addWidget(name)
        lab=QLabel(str(text)); lab.setWordWrap(True); lab.setTextInteractionFlags(Qt.TextSelectableByMouse); lab.setStyleSheet("font-size:22px;"); col.addWidget(lab)
        if role=="user":lay.addStretch();lay.addWidget(box,4)
        else:lay.addWidget(box,4);lay.addStretch()
        self.messages.insertWidget(self.messages.count()-1,row)
        if role=="user":self._follow=True     # sending a message always jumps to the bottom
        QTimer.singleShot(50,lambda:self.scroll.verticalScrollBar().setValue(self.scroll.verticalScrollBar().maximum()))
        return lab

    def submit(self):
        text=self.input.toPlainText().strip()
        if not text:return
        import re as _re
        if _re.fullmatch(r"(?:(?:방금|아까|이전|전|마지막)\s*(?:거|것|명령|꺼)?\s*)?(?:다시(?:\s*한\s*번)?|한\s*번\s*더|또|똑같이|같은\s*(?:거|걸로|명령)|반복|재실행|again|repeat|once\s+more|one\s+more\s+time)"
                        r"(?:\s*(?:다시|해|해줘|해봐|해 줘|실행(?:해)?(?:줘)?|가|가줘|ㄱ|go|do\s+it))?\s*[.!~]*",text,_re.I):
            prev=self.input.last()
            if not prev:
                self.input.clear();self.bubble("assistant","Nano","다시 보낼 이전 명령이 없습니다.");return
            text=prev
        else:
            self.input.remember(text)
        if is_stop_command(text):
            self.input.clear()
            self.emergency_stop()
            return
        if SEPARATED and self.mode=="joystick":
            self.input.clear()
            self.bubble("assistant","수동 제어","조이스틱 버튼과 스틱으로 운전하세요.")
            return
        if SEPARATED and self.mode in ("control","auto") and not self.motor_mode_ready:
            self.bubble("assistant","모드","모터 제어 모드 선택이 완료되지 않았습니다.")
            return
        if MANUAL_ONLY and self.mode=="control":
            self.input.clear()
            self.bubble("user","나",text)
            self.bubble("assistant","수동 제어","순정 조이스틱으로 복구되어 VLM 주행 명령은 실행되지 않습니다.")
            return
        if self.task and self.task.isRunning():
            # 2026-11-12: a camera question may be answered while the robot is still executing a motion
            if self.mode=="control" and looks_like_question(text) and not (getattr(self,"qa_task",None) and self.qa_task.isRunning()):
                self.input.clear();self.bubble("user","나",text)
                w=self.bubble("assistant","Nano · 질문","카메라로 확인 중 … (주행은 계속)")
                self.qa_task=VQA(text);self.qa_task.ready.connect(lambda t,w=w:w.setText(t));self.qa_task.start();return
            self.bubble("assistant","Nano","이전 요청을 처리 중입니다. (질문은 동시에 받을 수 있어요)"); return
        self.input.clear(); self.bubble("user","나",text)
        self.pending=self.bubble("assistant","Nano","처리 중 …")
        if self.mode=="control":
            self.task=Command(self.pipeline,text); self.task.ready.connect(lambda r,t=text:self.command_done({"text":t,**r}))
            self.task.progress.connect(lambda m,w=self.pending:w.setText(m))
        elif self.mode=="vqa":
            self.task=VQA(text); self.task.ready.connect(self.text_done)
        else:
            self.task=Auto(self.pipeline,text); self.task.ready.connect(self.auto_done)
        self.task.start()

    def emergency_stop(self):
        if MANUAL_ONLY:return
        # No queue behind a long turn or motion command.
        if getattr(self,'stop_task',None) is not None and self.stop_task.isRunning():return
        self.stop_task=StopWorker(self.pipeline)
        self.stop_task.ready.connect(self.stop_done)
        self.stop_task.start()

    def stop_done(self,result):
        self.bubble("assistant","정지",result)
        # Stop cancels current motion; the next explicit chat request
        # reselects chat at the robot. Never require a GUI re-arm.
        self.motor_mode_ready=True

    def command_done(self,r):
        self.pending.setText(r.get("reply","결과 없음"))
        try:
            with (ROOT/"commands.jsonl").open("a") as f:f.write(json.dumps({"time":time.time(),**r},ensure_ascii=False)+"\n")
        except Exception:pass

    def text_done(self,t): self.pending.setText(t)
    def auto_done(self,t):
        self.pending.setText(t if SEPARATED else "자율주행 계획 (실행 잠금)\n"+t)

    def update_battery(self):
        pct,charging=getattr(self,"_battery",(None,None))
        base_silent=False
        try:
            # Preferred source: battery packets on the robot sensor stream.
            rec=json.loads((DATA/"robot_battery.json").read_text())
            if time.time()-float(rec.get("received_at",0))<=5:
                pct=rec.get("percent"); current=rec.get("current_a")
                charging=None if pct is None else bool(rec.get("power_supply_status")==1 or (isinstance(current,(int,float)) and current>0.05))
                base_silent=pct is None
        except (OSError,ValueError,TypeError):
            pass
        if base_silent:
            text,color="배터리 정보 없음 · 베이스 응답 없음","#ff9999"
        elif not isinstance(pct,(int,float)):
            text,color="배터리 --","#999"
        else:
            state="충전 중" if charging else "방전 중" if charging is False else "상태 확인 중"
            text="배터리 %d%% · %s"%(round(pct),state)
            if pct<20 and charging is False:text+=" · 충전 필요 → 채팅에 \"도킹해\""
            color="#ff9999" if pct<15 and not charging else "#ffd47a" if pct<30 else "#8addbc"
        if getattr(self,"_battery_text",None)!=(text,color):
            self._battery_text=(text,color)
            self.battery_label.setText(text)
            self.battery_label.setStyleSheet("color:"+color+";font-size:20px;margin-left:18px;")

    def on_frames(self,cam,vox,status):
        if cam is not None:self.cam.setImage(cam)
        offline=status.startswith("CAMERA OFFLINE")
        self.cam.setOffline(offline)
        now=time.monotonic()
        if now-getattr(self,"_health_read_at",-float("inf"))>=2:
            self._health_read_at=now
            health=DATA/"nano_stack_health.json"
            try:
                record=json.loads(health.read_text())
                if time.time()-float(record.get("updated_at",0))<=50:
                    self._robot_online=bool(record.get("robot_online"))
                    self._wifi_online=bool(record.get("wifi_connected"))
                    self._dock_state=record.get("robot_is_docked") if self._robot_online else None
                    self._robot_docked=self._dock_state is True
                    self._controller_connected=bool(record.get("robot_controller_connected")) if self._robot_online else False
                    self._battery=(record.get("robot_battery_percent"),record.get("robot_battery_charging")) if self._robot_online else (None,None)
                else:
                    self._battery=(None,None)
                    self._robot_online=False
                    self._wifi_online=False
                    self._robot_docked=False
                    self._dock_state=None
                    self._controller_connected=False
            except (OSError,ValueError,TypeError):
                self._battery=(None,None)
                self._robot_online=False
                self._wifi_online=False
                self._robot_docked=False
                self._dock_state=None
                self._controller_connected=False
        robot_online=getattr(self,"_robot_online",False)
        wifi_online=getattr(self,"_wifi_online",False)
        bad_link=not robot_online or not wifi_online
        docked=robot_online and getattr(self,"_robot_docked",False)
        unknown_dock=robot_online and getattr(self,"_dock_state",None) is None
        controller=robot_online and getattr(self,"_controller_connected",False)
        # 2026-11-12: two states only — green "연결" / red "연결 끊김" (controller state no longer shown)
        connected=robot_online and wifi_online and not (DATA/"robot_link_off").exists()
        palette="#8addbc;" if connected else "#ff9999;"
        if getattr(self,"_status_color",None)!=palette:
            self._status_color=palette
            self.live.setStyleSheet("color:"+palette+"font-size:20px;")
        self.live.setText("● 연결" if connected else "○ 연결 끊김")
        self.update_battery()
        if connected and docked:
            self.footer.setText("충전 도크 결합 중")
            self.footer.show()
        else:
            self.footer.hide()

    def robot_link(self,what):
        if getattr(self,"link_task",None) and self.link_task.isRunning():return
        for b in (self.link_on,self.link_off):b.setEnabled(False)
        w=self.bubble("assistant","로봇 연결","로봇 연결 중 … (10~20초)" if what=="connect" else "연결 해제 중 …")
        self.link_task=LinkTask(what)
        def done(ok,msg,w=w):
            w.setText(msg)
            for b in (self.link_on,self.link_off):b.setEnabled(True)
        self.link_task.ready.connect(done);self.link_task.start()

    def dock_go(self):
        if self.task and self.task.isRunning():
            self.bubble("assistant","도킹","이전 요청을 처리 중입니다.");return
        self.bubble("user","나","도킹")
        self.pending=self.bubble("assistant","Nano","도크로 이동 시작 …")
        self.task=DockGo(self.pipeline)
        self.task.progress.connect(lambda m,w=self.pending:w.setText(m))
        self.task.path.connect(lambda w:(setattr(self.vox,'path',w),setattr(self.vox,'goal',w[-1] if w else None),self.vox.refresh()))
        self.task.ready.connect(self.map_goal_done);self.task.start()

    def relocalize(self):
        """2026-11-12: search from the current scan; if still uncertain, turn in place (45° steps) until found."""
        if self.task and self.task.isRunning():
            self.bubble("assistant","지도","이전 요청을 처리 중입니다.");return
        self.bubble("user","나","재위치 추정")
        self.pending=self.bubble("assistant","Nano","현재 스캔으로 위치 찾는 중 … (불확실하면 제자리 회전)")
        self.task=RelocTask(self.pipeline)
        self.task.progress.connect(lambda m,w=self.pending:w.setText(m))
        self.task.ready.connect(lambda t,w=self.pending:w.setText(t));self.task.start()

    def map_goal(self,x,y):
        """2026-11-12: in VLM autonomous mode a tap on the map = drive there (after confirmation)."""
        if self.mode!="auto":
            self.vox_info.setText("지도 클릭 이동은 'VLM 자율주행' 모드에서만 동작합니다 · 드래그 = 로봇 위치 지정");return
        if self.task and self.task.isRunning():
            self.bubble("assistant","지도","이전 요청을 처리 중입니다.");return
        self.vox.goal=(x,y);self.vox.path=None;self.vox.refresh()   # red dot at the tapped point
        import map_goto
        st=map_goto.pose()
        if st is not None:
            wps,err=map_goto.plan((st['x'],st['y']),(x,y),float(st.get('k',1.0)))
            self.vox.path=wps;self.vox.refresh()
            if err:
                self.vox.goal=None;self.vox.path=None;self.vox.refresh()
                self.bubble("assistant","지도","이동하지 않았습니다: "+err);return
        # pose unknown -> MapGo rotates in place to find it first (map_goto.localize_by_rotation)
        # 2026-11-12: no confirmation dialog (user request) — tap = go. 즉시 정지 still cancels.
        self.bubble("user","나",f"지도 위치로 이동 ({x:.2f}, {y:.2f})")
        self.pending=self.bubble("assistant","Nano","경로 주행 시작 …")
        self.task=MapGo(self.pipeline,(x,y))
        self.task.progress.connect(lambda m,w=self.pending:w.setText(m))
        self.task.path.connect(lambda w:(setattr(self.vox,'path',w),self.vox.refresh()))
        self.task.ready.connect(self.map_goal_done);self.task.start()

    def map_goal_done(self,t):
        self.pending.setText(t);self.vox.path=None;self.vox.goal=None;self.pipeline.on_path=None;self.vox.refresh()   # red dot cleared when the run ends

    def update_map(self):
        st=self.vox.refresh()
        if not st:txt="위치 추정기 응답 없음 (nano-map-localizer) · 지도를 눌러 끌면 위치 지정"
        elif st.get('localized'):
            import math
            txt=f"위치 확정 ({ {'manual_hint':'터치 지정','dock':'도크 기준'}.get(st.get('source'),'자동 인식') }) · x {st['x']:.2f} y {st['y']:.2f} · 방향 {math.degrees(st['yaw'])%360:.0f}° · 축척 {st.get('k',1):.2f} · 매칭 {st.get('score',0):.2f}"
        else:txt="위치 미확정 · "+str(st.get('note',''))
        if self.vox_info.text()!=txt:self.vox_info.setText(txt)

    def request_voxel(self):
        """Generate one static, enlarged semantic image; no live mesh/display load."""
        try:
            left=DATA/'stereo_left_latest.jpg'
            occ=DATA/'semantic_occ_latest.npz'
            now=time.time()
            if (not left.exists() or not occ.exists()
                    or now-left.stat().st_mtime>5
                    or now-occ.stat().st_mtime>20):
                self.vox_info.setText(
                    "VFM 데이터 오프라인: 최신 카메라 영상과 점유 결과를 기다리는 중")
                return
            im=render_bev()
            out=DATA/'semantic_bev_on_demand.png'
            im.save(out)
            buf=io.BytesIO()
            im.save(buf,format='PNG')
            qim=to_qimage(buf.getvalue(),1024)
            if not isinstance(self.vox,MapCanvas):self.vox.setImage(qim)
            summary=vfm_scene()
            main=summary['classes'][:3]
            classes=", ".join(f"{name} {count:,}" for name,count in main)
            self.vox_info.setText(
                f"최근 {summary['snapshot_age_s']:.1f}초 · {classes} · 위치 미보정")
            if getattr(self,'voxel_dialog',None) is not None:
                self.voxel_dialog.close()
            dlg=QDialog(self)
            dlg.setWindowTitle("VFM 추정 점유 이미지 · 실시간 3D 렌더 아님")
            dlg.setStyleSheet("background:#1a1e26;color:#eee;")
            ly=QVBoxLayout(dlg)
            picture=QLabel()
            picture.setAlignment(Qt.AlignCenter)
            picture.setPixmap(QPixmap.fromImage(qim).scaled(
                1024,610,Qt.KeepAspectRatio,Qt.SmoothTransformation))
            ly.addWidget(picture)
            close=QPushButton("복셀 이미지 닫기")
            close.clicked.connect(dlg.close)
            ly.addWidget(close)
            self.voxel_dialog=dlg
            dlg.resize(1050,690)
            dlg.show()
        except Exception as ex:
            self.vox_info.setText("복셀 표시 실패: "+str(ex))
            self.bubble("assistant","VFM","복셀 표시 실패: "+str(ex))

    def closeEvent(self,e):
        self.frames.stop(); self.frames.wait(1000); e.accept()

if __name__=="__main__":
    app=QApplication(sys.argv); w=Panel(); w.showNormal(); sys.exit(app.exec_())
