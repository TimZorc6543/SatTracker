"""SatTracker desktop application. Run: python main.py."""
import sys
import time
import threading
from datetime import timedelta
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from PySide6 import QtCore as Q, QtGui as G, QtWidgets as W
import mount
import satellites as sat
from connection import Link, pulses, FAULTS, MODES
from live_sky import LiveSky
import location_lookup

ROOT=Path(__file__).parent
LOG=ROOT/'session.log'


class SkyMap(W.QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(360,360)
        self.setSizePolicy(W.QSizePolicy.Policy.Expanding,W.QSizePolicy.Policy.Expanding)
        self.path=None;self.targets=[];self.mount_point=None

    def paintEvent(self,event):
        p=G.QPainter(self)
        p.setRenderHint(G.QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(),G.QColor('white'))
        cx,cy=self.width()/2,self.height()/2
        r=min(self.width(),self.height())/2-32
        center=Q.QPointF(cx,cy)

        def point(a,h):
            theta=np.radians(a);d=r*(90-h)/90
            return Q.QPointF(cx+d*np.sin(theta),cy-d*np.cos(theta))

        def pen(color,width=1):
            p.setPen(G.QPen(G.QColor(color),width))

        def centered(text,xy,w=42,h=18):
            p.drawText(Q.QRectF(xy.x()-w/2,xy.y()-h/2,w,h),
                       Q.Qt.AlignmentFlag.AlignCenter,text)

        pen('#8196aa',1.4);p.setBrush(G.QColor('#edf4fa'))
        p.drawEllipse(center,r,r)
        p.setBrush(Q.Qt.BrushStyle.NoBrush)
        # 15° elevation rings; 30° increments are emphasized.
        for h in range(15,90,15):
            pen('#9fb2c4' if h%30==0 else '#cad7e2')
            rr=r*(90-h)/90
            p.drawEllipse(center,rr,rr)
        # Azimuth spokes every 15°, with compass directions outside the rim.
        compass={0:'N',45:'NE',90:'E',135:'SE',180:'S',225:'SW',270:'W',315:'NW'}
        for a in range(0,360,15):
            pen('#9fb2c4' if a%45==0 else '#d3dde6')
            p.drawLine(center,point(a,0))
            pen('#7690a5')
            p.drawLine(point(a,0),point(a,-1.7 if a%30==0 else -.8))
        pen('#42586d')
        for a,title in compass.items():
            centered(title,point(a,-6.2))
        for a in (30,60,120,150,210,240,300,330):
            centered(str(a)+'°',point(a,-5.7))
        pen('#536c80')
        for h in range(15,90,15):
            p.drawText(point(75,h)+Q.QPointF(3,-3),f'{h}°')
        centered('90°',center+Q.QPointF(0,-10),30,16)

        # Confine the pass path to the map; markers can straddle the rim.
        clip=G.QPainterPath();clip.addEllipse(center,r,r)
        p.save();p.setClipPath(clip)
        if self.path is not None:
            a,h=self.path;pen('#2573a9',2.2)
            pts=[point(x,y) for x,y in zip(a,h) if y>=0]
            if len(pts)>1:p.drawPolyline(G.QPolygonF(pts))
            if pts:
                p.drawEllipse(pts[0],3,3);p.drawEllipse(pts[-1],3,3)
                p.drawText(pts[0]+Q.QPointF(5,-5),'Start')
                p.drawText(pts[-1]+Q.QPointF(5,14),'End')
        p.restore()
        # Numbered markers correspond to the left-hand table. Full names stay
        # in the table so dozens of satellites cannot clutter the plot.
        for number,a,h,selected in self.targets:
            if h<0:continue
            xy=point(a,h)
            pen('#1466a8' if selected else '#526c82',1.2)
            p.setBrush(G.QColor('#1466a8' if selected else 'white'))
            p.drawEllipse(xy,9,9)
            pen('white' if selected else '#243d54')
            centered(str(number),xy,19,18)
        if self.mount_point is not None:
            a,h=self.mount_point
            if h>=0:
                xy=point(a,h);pen('#c33729',2)
                p.setBrush(Q.Qt.BrushStyle.NoBrush)
                p.drawEllipse(xy,8,8)
                p.drawLine(xy+Q.QPointF(-11,0),xy+Q.QPointF(11,0))
                p.drawLine(xy+Q.QPointF(0,-11),xy+Q.QPointF(0,11))
        p.end()


def button(text,fn):
    b=W.QPushButton(text);b.clicked.connect(fn);return b


def spin(lo,hi,value,decimals=0,step=1):
    b=W.QDoubleSpinBox();b.setMinimumHeight(28);b.setRange(lo,hi);b.setDecimals(decimals);b.setSingleStep(step);b.setValue(value);return b


def row(*items):
    layout=W.QHBoxLayout()
    for x in items:layout.addWidget(x)
    return layout


def group(title,layout):
    g=W.QGroupBox(title);g.setLayout(layout);return g


def label(text=''):
    l=W.QLabel(text);l.setWordWrap(True);return l


class Window(W.QMainWindow):
    def __init__(self):
        super().__init__();self.setWindowTitle('ATTM SatTracker');self.resize(1260,860)
        self.cfg=mount.load_config();self.catalog=sat.Catalogue();self.link=Link()
        self.base=None;self.reference_field=None;self.verified=False;self.generation=0
        self.clock=None;self.manual_clock=None;self.offline_clock_anchor=None
        self.pool=ThreadPoolExecutor(max_workers=1);self.pending=None;self.pending_callback=None
        self.location_running=False;self.location_cancel=threading.Event()
        self.passes=[];self.preview=None;self.preview_key=None;self.watch=set(map(str,self.cfg.get('watch',[])))
        self.last_live=0;self.fields={};self.selected=None;self.log_lines=[]
        self.live_mode='watch'
        self.live_pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='sky')
        self.live_calculator=LiveSky();self.live_future=None;self.live_generation=0
        self.live_rows=[];self.live_selection=None
        root=W.QWidget();v=W.QVBoxLayout(root);self.setCentralWidget(root)
        self.connection_status=label('Disconnected');self.motion_status=label('Unhomed')
        self.battery=label('Battery —');self.align_status=label('Alignment —')
        self.stop_btn=button('Stop',self.link.stop);self.estop_btn=button('EMERGENCY STOP',self.emergency)
        self.estop_btn.setObjectName('emergencyStop')
        v.addLayout(row(self.connection_status,self.motion_status,self.battery,self.align_status,self.stop_btn,self.estop_btn))
        self.tabs=W.QTabWidget();v.addWidget(self.tabs,1)
        self.tracking_tab();self.manual_tab();self.setup_tab()
        self.message=label('Enable motion only after commissioning.');v.addWidget(self.message)
        self.timer=Q.QTimer(self);self.timer.timeout.connect(self.refresh);self.timer.start(150)
        self.populate();self.log('SatTracker started');self.refresh()

    def log(self,text):
        line=f'{sat.now().isoformat(timespec="seconds")}  {text}'
        self.log_lines.append(line);self.message.setText(text)
        try:
            with LOG.open('a',encoding='utf-8') as f:f.write(line+'\n')
        except OSError:self.message.setText(text+' (log unavailable)')

    def error(self,ex):self.log(str(ex));W.QMessageBox.warning(self,'SatTracker',str(ex))

    def confirm(self,text):
        return W.QMessageBox.question(self,'Confirm',text,W.QMessageBox.StandardButton.Yes|W.QMessageBox.StandardButton.No)==W.QMessageBox.StandardButton.Yes

    def job(self,name,fn,callback=None):
        try:
            self.link.submit(name,fn);self.job_callback=(name,callback)
        except ValueError as ex:self.error(ex)

    def data_job(self,name,fn,callback):
        if self.pending is not None:return self.error('A calculation or download is already running')
        self.log(name);self.pending=self.pool.submit(fn);self.pending_callback=callback

    def tracking_tab(self):
        tab=W.QWidget();outer=W.QHBoxLayout(tab);right=W.QVBoxLayout()
        # The left column scrolls independently; satellite rows never resize the map.
        scroll=W.QScrollArea();scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Q.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        left_body=W.QWidget();left=W.QVBoxLayout(left_body)
        left.setContentsMargins(8,8,10,8)
        scroll.setWidget(left_body);scroll.setMinimumWidth(530)
        outer.addWidget(scroll,1);outer.addLayout(right,1);self.tabs.addTab(tab,'Tracking')
        self.search=W.QLineEdit();self.search.setPlaceholderText('Search satellite name or NORAD ID')
        self.search.textChanged.connect(self.populate);self.satellite=W.QComboBox();self.satellite.setMinimumHeight(28)
        self.satellite.currentIndexChanged.connect(self.choose_satellite);self.catalog_count=label()
        self.group=W.QComboBox();self.group.setMinimumHeight(28);self.group.addItems(sat.GROUPS)
        self.download_btn=button('Download group',self.download)
        self.import_btn=button('Import TLE / JSON',self.import_catalog)
        self.single_btn=button('Download NORAD ID',self.download_id)
        self.watch_btn=button('Watch / unwatch',self.toggle_watch)
        self.clear_watch_btn=button('Clear watchlist',self.clear_watch)
        left.addWidget(self.search);left.addWidget(self.satellite);left.addWidget(self.catalog_count)
        left.addLayout(row(self.group,self.download_btn))
        left.addLayout(row(self.single_btn,self.import_btn))
        self.predict_btn=button('Predict passes',self.predict);self.clock_btn=button('Verify clock (internet)',self.verify_clock)
        self.manual_clock_btn=button('Confirm checked clock',self.confirm_clock)
        left.addLayout(row(self.predict_btn,self.clock_btn,self.manual_clock_btn))
        self.clock_label=label('Clock not verified');left.addWidget(self.clock_label)
        self.pass_table=W.QTableWidget(0,5);self.pass_table.setHorizontalHeaderLabels(['Start (local)','End (local)','Peak','Duration','Feasibility'])
        self.pass_table.setSelectionBehavior(W.QAbstractItemView.SelectionBehavior.SelectRows)
        self.pass_table.setSelectionMode(W.QAbstractItemView.SelectionMode.SingleSelection)
        self.pass_table.setEditTriggers(W.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.pass_table.horizontalHeader().setSectionResizeMode(W.QHeaderView.ResizeMode.Stretch)
        self.pass_table.itemSelectionChanged.connect(self.invalidate_preview)
        self.pass_table.setFixedHeight(180);left.addWidget(self.pass_table)
        self.trim_start=spin(0,7200,0);self.trim_end=spin(0,7200,0)
        self.trim_start.valueChanged.connect(self.invalidate_preview);self.trim_end.valueChanged.connect(self.invalidate_preview)
        left.addLayout(row(label('Trim start (s)'),self.trim_start,label('Trim end (s)'),self.trim_end))
        self.preview_btn=button('Preview / check pass',self.preview_pass);self.schedule_btn=button('Schedule selected pass',self.schedule)
        left.addLayout(row(self.preview_btn,self.schedule_btn))
        self.pass_info=label('Select a pass to preview.');left.addWidget(self.pass_info)
        left.addLayout(row(self.watch_btn,self.clear_watch_btn))
        self.sat_info=label('No satellite selected');left.addWidget(self.sat_info)

        self.live_mode_btn=button('Show: Watchlist',self.cycle_live_mode)
        self.live_mode_btn.setToolTip('Switch between your watchlist and the nearest visible satellites.')
        self.nearest_count=W.QSpinBox();self.nearest_count.setMinimumHeight(28)
        self.nearest_count.setRange(1,32)
        self.nearest_count.setValue(max(1,min(32,int(self.cfg.get('nearest_count',10)))))
        self.nearest_count.setEnabled(False)
        self.nearest_count.valueChanged.connect(self.change_nearest_count)
        left.addLayout(row(self.live_mode_btn,label('Nearest count'),self.nearest_count))
        self.live=label('Watchlist —');left.addWidget(self.live)
        self.live_table=W.QTableWidget(0,5)
        self.live_table.setHorizontalHeaderLabels(['#','Satellite','Azimuth','Elevation','Range (km)'])
        self.live_table.setSelectionBehavior(W.QAbstractItemView.SelectionBehavior.SelectRows)
        self.live_table.setSelectionMode(W.QAbstractItemView.SelectionMode.SingleSelection)
        self.live_table.setEditTriggers(W.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.live_table.setAlternatingRowColors(True)
        self.live_table.verticalHeader().hide()
        self.live_table.verticalHeader().setDefaultSectionSize(26)
        header=self.live_table.horizontalHeader()
        header.setSectionResizeMode(W.QHeaderView.ResizeMode.Fixed)
        header.setSectionResizeMode(1,W.QHeaderView.ResizeMode.Stretch)
        for column,width in ((0,32),(2,72),(3,72),(4,84)):
            self.live_table.setColumnWidth(column,width)
        self.live_table.setFixedHeight(184)
        self.live_table.setToolTip('Double-click a row to select that satellite for pass prediction.')
        self.live_table.cellDoubleClicked.connect(self.select_live_satellite)
        left.addWidget(self.live_table)
        left.addStretch()
        self.sky=SkyMap();right.addWidget(self.sky,1)
        right.addWidget(label('Numbers: satellite list · Blue: selected satellite / path · Red: mount pointing'))
        self.track_axes=label('RA —     DEC —')
        self.countdown=label('No scheduled pass');right.addLayout(row(self.track_axes,self.countdown))
        self.az_corr=spin(-15,15,0,2,.25);self.el_corr=spin(-15,15,0,2,.25)
        self.apply_corr=button('Apply correction',self.apply_correction)
        right.addWidget(label('Pointing correction (degrees)'))
        right.addLayout(row(label('Azimuth'),self.az_corr,label('Elevation'),self.el_corr,self.apply_corr))
        self.az_corr.valueChanged.connect(self.offset_changed);self.el_corr.valueChanged.connect(self.offset_changed)
        self.correction_status=label('Correction —');right.addWidget(self.correction_status)
        # Reserve consistent space for dynamic status and prevent word wrap
        # from changing the circle diameter during tracking.
        for status in (self.track_axes,self.countdown,self.correction_status):
            status.setFixedHeight(34 if status is not self.correction_status else 28)
            status.setAlignment(Q.Qt.AlignmentFlag.AlignVCenter)

    def manual_tab(self):
        tab=W.QWidget();v=W.QVBoxLayout(tab);self.tabs.addTab(tab,'Manual control')
        self.axes=label('RA —     DEC —');v.addWidget(self.axes)
        self.jog_size=spin(.1,30,1,2,.5)
        self.ra_minus=button('RA −',lambda:self.jog(0,-1));self.ra_plus=button('RA +',lambda:self.jog(0,1))
        self.dec_minus=button('DEC −',lambda:self.jog(1,-1));self.dec_plus=button('DEC +',lambda:self.jog(1,1))
        v.addLayout(row(label('Jog angle (°)'),self.jog_size,self.ra_minus,self.ra_plus,self.dec_minus,self.dec_plus))
        self.goto_az=spin(0,360,0,2,1);self.goto_el=spin(0,90,45,2,1)
        self.goto_btn=button('Move to coordinates',self.goto)
        v.addLayout(row(label('Azimuth'),self.goto_az,label('Elevation'),self.goto_el,self.goto_btn))
        self.home_btn=button('Return home',self.return_home);v.addWidget(self.home_btn)
        v.addWidget(label('Raw RA/DEC jog directions are motor directions. Actual sky pointing is calculated after verified alignment.'))
        v.addStretch()

    def setup_tab(self):
        tab=W.QWidget();outer=W.QVBoxLayout(tab);self.tabs.addTab(tab,'Setup')
        self.connect_btn=button('Connect',lambda:self.link.connect(self.cfg['ip'],self.cfg['port']))
        self.disconnect_btn=button('Disconnect',self.disconnect)
        self.reset_btn=button('Clear fault / release motors',self.reset)
        self.register_btn=button('Register mechanical home',self.register_home)
        self.align_btn=button('Read IMU at home',self.align)
        self.verify_btn=button('Verify alignment (moves axes)',self.verify)
        outer.addLayout(row(self.connect_btn,self.disconnect_btn,self.reset_btn))
        outer.addLayout(row(self.register_btn,self.align_btn,self.verify_btn))
        self.imu_label=label('IMU —');outer.addWidget(self.imu_label)
        self.home_info=label('Motor home and absolute alignment must be established each connection.');outer.addWidget(self.home_info)
        self.profile_combo=W.QComboBox()
        self.profile_combo.setMinimumHeight(28)
        self.profile_combo.setPlaceholderText('Choose saved settings')
        self.profile_load_btn=button('Load profile',self.load_profile)
        self.profile_status=label()
        outer.addLayout(row(label('Saved settings'),self.profile_combo,self.profile_load_btn,self.profile_status))
        self.profile_combo.currentIndexChanged.connect(self.refresh_profile_buttons)
        scroll=W.QScrollArea();scroll.setWidgetResizable(True);body=W.QWidget();grid=W.QHBoxLayout(body)
        configs=[
            ('Observer and pass settings',[
                ('latitude','Latitude (°)',-90,90,6),('longitude','Longitude (°)',-180,180,6),('elevation','Elevation (m)',-500,10000,1),
                ('min_elevation','Minimum elevation (°)',0,85,1),('hours','Prediction hours',1,72,0),('max_age_hours','Max element age (h)',1,168,0),
                ('declination','Magnetic declination (east +°)',-180,180,2)]),
            ('Mount and limits',[
                ('ra_ppd','RA pulses / degree',100,100000,3),('dec_ppd','DEC pulses / degree',100,100000,3),
                ('ra_sign','RA direction (±1)',-1,1,0),('dec_sign','DEC direction (±1)',-1,1,0),
                ('ra_min','RA minimum raw (°)',-180,-.1,1),('ra_max','RA maximum raw (°)',.1,180,1),
                ('dec_min','DEC minimum raw (°)',-180,-.1,1),('dec_max','DEC maximum raw (°)',.1,180,1),
                ('rate','Max pulses/s',100,mount.MAX_RATE,0),('accel','Max pulses/s²',100,mount.MAX_ACCEL,0)]),
            ('IMU orientation',[
                ('imu_yaw_offset','Heading convention / offset (°)',-360,360,2),
                ('sensor_roll','Mounting roll (°)',-180,180,2),('sensor_pitch','Mounting pitch (°)',-180,180,2),('sensor_yaw','Mounting yaw (°)',-180,180,2),
                ('verify_angle','Verification jog (°)',1,20,1),('verify_tolerance','Verification tolerance (°)',.1,10,1)])]
        for title,items in configs:
            form=W.QFormLayout()
            for k,name,lo,hi,d in items:
                b=spin(lo,hi,self.cfg[k],d);self.fields[k]=b;form.addRow(name,b)
            if title=='Observer and pass settings':
                self.location_btn=button('Get online location',self.get_location)
                self.location_info=label('Browser location permission and internet required.')
                form.addRow(self.location_btn)
                form.addRow(self.location_info)
                self.ip=W.QLineEdit(self.cfg['ip']);self.port=spin(1,65535,self.cfg['port']);form.addRow('Controller IP',self.ip);form.addRow('TCP port',self.port)
                self.auto_home=W.QCheckBox('Return home after pass');self.auto_home.setChecked(self.cfg['return_home']);form.addRow(self.auto_home)
            if title=='IMU orientation':
                form.addRow(label('Calibration requires released motors and a clear, stationary location. Follow the exact IMU revision instructions.'))
                for cmd,title2 in [('ACC','Calibrate accelerometer'),('MAG','Start spherical magnetic calibration'),('MAGOLD','Start older magnetic calibration'),('FINISH','Finish calibration'),('SAVE','Save IMU calibration')]:
                    form.addRow(button(title2,lambda _,c=cmd:self.calibrate(c)))
            grid.addWidget(group(title,form),1)
        scroll.setWidget(body);outer.addWidget(scroll,1)
        self.profile_name=W.QLineEdit(str(self.cfg.get('active_profile') or ''))
        self.profile_name.setPlaceholderText('e.g. Bovec or Ljubljana')
        self.profile_name.setMaxLength(64)
        self.save_btn=button('Save settings',self.save)
        self.log_btn=button('View session log',self.show_log)
        outer.addLayout(row(label('Save as profile'),self.profile_name,self.save_btn,self.log_btn))
        self.populate_profiles()
        outer.addWidget(label('Important: default ±10° travel is for bench commissioning only. Set verified clearance limits before satellite operation.'))

    def populate(self):
        previous=self.selected;entries=self.catalog.entries(self.search.text())
        self.satellite.blockSignals(True);self.satellite.clear()
        for key,name in entries[:1500]:self.satellite.addItem(f'{name}  [{key}]',key)
        idx=self.satellite.findData(previous)
        if idx>=0:self.satellite.setCurrentIndex(idx)
        self.satellite.blockSignals(False)
        self.catalog_count.setText(f'{len(self.catalog.records):,} cached · {len(entries):,} matching'+(' (first 1,500 shown; search to narrow)' if len(entries)>1500 else ''))
        self.choose_satellite()

    def choose_satellite(self):
        key=self.satellite.currentData()
        if key!=self.selected:
            self.selected=key;self.passes=[];self.pass_table.setRowCount(0);self.invalidate_preview()
            self.live_selection=None
        if key:
            try:
                i=self.catalog.info(key);self.sat_info.setText(f'{i["name"]}   NORAD {i["id"]}   Period {i["period"]:.1f} min   Inclination {i["inclination"]:.1f}°\nEpoch {i["epoch"]:%Y-%m-%d %H:%M} UTC · Age {i["age_hours"]:.1f} h · e={i["eccentricity"]:.4f}')
            except Exception as ex:self.sat_info.setText(str(ex))
        else:self.sat_info.setText('No orbital data. Download a group while online or import a local TLE/JSON file.')

    def updated_catalog(self,result):
        self.log(f'Catalogue: {result[0]} saved, {result[1]} skipped');self.passes=[];self.pass_table.setRowCount(0);self.populate();self.invalidate_preview();self.reset_live()

    def download(self):
        g=sat.GROUPS[self.group.currentText()]
        self.data_job('Downloading orbital data…',lambda:self.catalog.download(group=g),self.updated_catalog)

    def download_id(self):
        s,ok=W.QInputDialog.getText(self,'Download satellite','NORAD ID:')
        if ok:self.data_job('Downloading satellite…',lambda:self.catalog.download(norad=s.strip()),self.updated_catalog)

    def import_catalog(self):
        path,_=W.QFileDialog.getOpenFileName(self,'Import orbital elements','','Orbital files (*.tle *.txt *.json);;All files (*)')
        if path:self.data_job('Importing orbital data…',lambda:self.catalog.import_file(path),self.updated_catalog)

    def save_watch(self):
        cfg=self.cfg.copy()
        cfg['watch']=sorted(self.watch)
        try:
            mount.save_config(cfg)
        except (OSError,ValueError) as ex:
            self.error(ex)
            self.watch=set(map(str,self.cfg.get('watch',[])))
            return False
        self.cfg=cfg
        self.reset_live()
        return True

    def toggle_watch(self):
        if not self.selected:return
        if self.selected in self.watch:self.watch.remove(self.selected)
        elif len(self.watch)<32:self.watch.add(self.selected)
        else:return self.error('Watch list limit: 32 satellites')
        if self.save_watch():self.log(f'{len(self.watch)} watched satellites')

    def clear_watch(self):
        if not self.watch:return
        self.watch.clear()
        if self.save_watch():self.log('Watchlist cleared')

    def cycle_live_mode(self):
        self.live_mode='nearest' if self.live_mode=='watch' else 'watch'
        self.live_mode_btn.setText('Show: Nearest satellites' if self.live_mode=='nearest' else 'Show: Watchlist')
        self.nearest_count.setEnabled(self.live_mode=='nearest')
        self.reset_live()

    def change_nearest_count(self,count):
        # This is a display preference, not a mount setting.
        cfg=self.cfg.copy();cfg['nearest_count']=count
        try:
            mount.save_config(cfg);self.cfg=cfg
        except (OSError,ValueError) as ex:self.log(f'Could not save display preference: {ex}')
        self.reset_live()

    def reset_live(self):
        self.live_generation+=1
        self.last_live=0
        self.live_rows=[]
        self.live_table.setRowCount(0)
        self.sky.targets=[]
        self.live.setText('Calculating nearest satellites…' if self.live_mode=='nearest' else f'Watchlist · {len(self.watch)} saved')
        self.sky.update()

    def select_live_satellite(self,row,column):
        if row>=len(self.live_rows):return
        key=self.live_rows[row].key
        if self.link.busy:return
        # Searching by NORAD ID also works for satellites outside the first
        # 1,500 unfiltered entries.
        self.search.setText(key)
        index=self.satellite.findData(key)
        if index>=0:self.satellite.setCurrentIndex(index)

    def update_live_table(self,rows):
        # Preserve the selected row by satellite ID and retain vertical scroll.
        old=self.live_table.currentRow()
        old_id=self.live_rows[old].key if 0<=old<len(self.live_rows) else None
        bar=self.live_table.verticalScrollBar();scroll=bar.value()
        self.live_rows=rows
        self.live_table.setUpdatesEnabled(False)
        self.live_table.setRowCount(len(rows))
        self.sky.targets=[]
        for i,r in enumerate(rows):
            active=r.key==self.selected
            stale=r.age>self.cfg['max_age_hours']
            values=(str(i+1),r.name,f'{r.azimuth:.1f}°',f'{r.elevation:.1f}°',f'{r.distance:,.0f}')
            for j,value in enumerate(values):
                item=self.live_table.item(i,j)
                if item is None:
                    item=W.QTableWidgetItem()
                    self.live_table.setItem(i,j,item)
                item.setText(value)
                item.setToolTip(f'{r.name} · NORAD {r.key} · Element age {r.age:.1f} h'+(' (stale)' if stale else ''))
                if j!=1:item.setTextAlignment(Q.Qt.AlignmentFlag.AlignCenter)
                color='#8b5a11' if stale else '#1466a8' if active else '#737d85' if r.elevation<0 else '#20262c'
                item.setForeground(G.QBrush(G.QColor(color)))
            self.sky.targets.append((i+1,r.azimuth,r.elevation,active))
        self.live_table.clearSelection()
        if old_id is not None:
            index=next((i for i,r in enumerate(rows) if r.key==old_id),None)
            if index is not None:self.live_table.selectRow(index)
        bar.setValue(scroll)
        self.live_table.setUpdatesEnabled(True)
        visible=sum(r.elevation>=0 for r in rows)
        if self.live_mode=='watch':
            self.live.setText(f'Watchlist · {len(self.watch)} saved · {visible} above horizon')
        elif not self.catalog.records:
            self.live.setText('No cached satellites. Download or import orbital data.')
        else:
            self.live.setText(f'Nearest · {len(rows)} above horizon · fresh orbital data')
        self.live_selection=self.selected
        self.sky.update()

    def refresh_live(self):
        self.clear_watch_btn.setEnabled(bool(self.watch))
        self.watch_btn.setEnabled(bool(self.selected))
        self.watch_btn.setText('Unwatch selected' if self.selected in self.watch else 'Watch selected')
        if self.live_future is not None and self.live_future.done():
            future=self.live_future;self.live_future=None
            try:
                generation,rows=future.result()
                if generation==self.live_generation:self.update_live_table(rows)
            except Exception as ex:
                self.live.setText(f'Live calculation unavailable: {ex}')
        if self.live_selection!=self.selected and self.live_rows:
            self.update_live_table(self.live_rows)
        now=time.monotonic()
        if self.live_future is not None or now-self.last_live<1:return
        self.last_live=now
        generation=self.live_generation
        records=self.catalog.records;cfg=self.cfg.copy();instant=sat.now()
        count=self.nearest_count.value();mode=self.live_mode;keys=tuple(sorted(self.watch))
        def calculate():
            if mode=='nearest':
                rows=self.live_calculator.nearest(records,cfg,instant,count)
            else:
                rows=self.live_calculator.watch(records,keys,cfg,instant)
            return generation,rows
        self.live_future=self.live_pool.submit(calculate)

    def predict(self):
        if not self.selected:return self.error('Choose a satellite first')
        key=self.selected;cfg=self.cfg.copy();obj=self.catalog.get(key)
        def done(rows):
            if key!=self.selected:return
            self.passes=rows;self.pass_table.setRowCount(len(rows))
            for n,p in enumerate(rows):
                values=[p['start'].astimezone().strftime('%m-%d %H:%M:%S'),p['end'].astimezone().strftime('%m-%d %H:%M:%S'),f'{p["peak"]:.1f}°',f'{(p["end"]-p["start"]).total_seconds()/60:.1f} min',p.get('check','Not checked')]
                for j,val in enumerate(values):self.pass_table.setItem(n,j,W.QTableWidgetItem(val))
            self.invalidate_preview();self.log(f'{len(rows)} predicted passes')
        base=self.base.copy() if self.verified else None
        current=pulses(self.link.status) if self.link.status and self.link.status['home'] else None
        def calculate():
            rows=sat.predict(obj,cfg)
            for p in rows:
                try:
                    sat.fresh(obj,p['start'],cfg);sat.fresh(obj,p['end'],cfg)
                    if base is None or current is None:raise ValueError('Align first')
                    t=sat.trajectory(obj,cfg,p['start'],p['end'])
                    plan=mount.make_plan(t['az'],t['alt'],current,base,cfg)
                    if p['start'].timestamp()-time.time()<plan['lead']*mount.DT+3:raise ValueError('Too late; trim start')
                    p['check']='Feasible'
                except ValueError as ex:p['check']=str(ex)
            return rows
        self.data_job('Predicting passes…',calculate,done)

    def invalidate_preview(self,*_):
        self.preview=None;self.preview_key=None
        if not self.link.busy:self.sky.path=None
        self.sky.update()
        self.pass_info.setText('Preview the chosen pass to check feasibility.')

    def offset_changed(self,*_):
        if not self.link.busy:self.invalidate_preview()

    def offset(self):return self.az_corr.value(),self.el_corr.value()

    def get_selected_pass(self):
        n=self.pass_table.currentRow()
        if n<0 or n>=len(self.passes):raise ValueError('Select a predicted pass')
        p=self.passes[n]
        return n,p['start']+timedelta(seconds=self.trim_start.value()),p['end']-timedelta(seconds=self.trim_end.value())

    def preview_pass(self):
        try:n,start,end=self.get_selected_pass()
        except ValueError as ex:return self.error(ex)
        if not self.selected:return
        key=self.selected;cfg=self.cfg.copy();base=self.base.copy() if self.verified else None
        current=pulses(self.link.status) if self.link.status and self.link.status['home'] else None
        obj=self.catalog.get(key);offset=self.offset()
        def work():
            t=sat.trajectory(obj,cfg,start,end)
            try:
                sat.fresh(obj,start,cfg);sat.fresh(obj,end,cfg)
                if base is None or current is None:raise ValueError('Verified alignment required')
                plan=mount.make_plan(t['az'],t['alt'],current,base,cfg,offset)
                if start.timestamp()-time.time()<plan['lead']*mount.DT+3:raise ValueError('Too late to preposition; trim start or choose another pass')
                return t,plan,'Feasible'
            except ValueError as ex:return t,None,str(ex)
        def done(result):
            if self.selected!=key or self.pass_table.currentRow()!=n:return
            t,plan,reason=result;self.sky.path=(t['az'][::10],t['alt'][::10]);self.sky.update()
            self.preview=(t,plan);self.preview_key=(key,n,start,end,offset)
            self.pass_table.setItem(n,4,W.QTableWidgetItem(reason))
            detail=f'{reason} · Peak {max(t["alt"]):.1f}° · Range {min(t["distance"]):.0f}–{max(t["distance"]):.0f} km'
            if plan:detail+=f' · Preposition {plan["lead"]*mount.DT:.1f} s'
            self.pass_info.setText(detail);self.log('Pass preview: '+reason)
        self.data_job('Calculating pass trajectory…',work,done)

    def clock_ok(self):
        if self.clock and self.clock.verdict()=='Passed':return True
        if self.manual_clock:
            wall,mono=self.manual_clock;age=time.monotonic()-mono
            return 0<=age<3600 and abs(time.time()-wall-age)<.05
        return False

    def verify_clock(self):
        def done(sample):
            self.clock=sample;self.manual_clock=None;self.log(f'Clock {sample.verdict()}: offset {sample.offset*1000:+.0f} ms, RTT {sample.delay*1000:.0f} ms')
        self.data_job('Checking NTP clock…',sat.check_clock,done)

    def confirm_clock(self):
        if self.confirm('Only use this offline override if you independently verified your laptop UTC time. This is not an NTP measurement. Confirmation expires after one hour.'):
            self.manual_clock=(time.time(),time.monotonic());self.log('Clock manually confirmed (not independently measured by app)')

    def schedule(self):
        try:
            n,start,end=self.get_selected_pass()
            if not self.verified or self.base is None:raise ValueError('Verify alignment first')
            if not self.clock_ok():raise ValueError('Verify the computer clock first (or independently confirm offline)')
            if not self.preview or not self.preview[1] or self.preview_key!=(self.selected,n,start,end,self.offset()):raise ValueError('Run a valid preview first')
            t=self.preview[0];cfg=self.cfg.copy();base=self.base.copy();obj=self.catalog.get(self.selected);s=self.link.status
            if not s or not s['home']:raise ValueError('Register home')
            sat.fresh(obj,start,cfg);sat.fresh(obj,end,cfg)
            plan=mount.make_plan(t['az'],t['alt'],pulses(s),base,cfg,self.offset())
            begin=start.timestamp()-plan['lead']*mount.DT
            if begin-time.time()<3:raise ValueError('Too late; trim start or select another pass')
            if not self.confirm(f'Schedule {obj.name} for {start.astimezone():%H:%M:%S}? The mount will move automatically before the pass. Check antenna, counterweight and cable clearance and supervise the mount.'):return
            def run(link):
                result=link.motion(plan['path'],cfg,begin,plan,(t['az'],t['alt'],base),self.clock_ok)
                if cfg['return_home']:link.motion(mount.move([0,0],pulses(link.exchange('S')),cfg),cfg)
                return result
            self.job('Satellite pass: '+obj.name,run,lambda result:self.log(result))
        except (ValueError,KeyError) as ex:self.error(ex)

    def apply_correction(self):
        if self.link.track_start is None:return self.error('Apply live corrections during satellite tracking; for preview use the fields directly.')
        self.link.correction(self.offset());self.log('Correction requested; takes effect after buffered frames')

    def emergency(self):
        self.link.estop();self.base=None;self.verified=False;self.invalidate_preview();self.log('Emergency stop requested')

    def disconnect(self):
        if self.link.busy and not self.confirm('Disconnecting during motion will emergency-stop. Continue?'):return
        self.link.disconnect();self.base=None;self.verified=False;self.invalidate_preview()

    def reset(self):
        if not self.confirm('Clear fault and disable both motor drivers? Support the balanced mount. Mechanical home will be lost.'):return
        self.base=None;self.verified=False
        self.job('Clear fault',lambda link:link.exchange('RESET'))

    def register_home(self):
        if not self.confirm('With motors released, place the mount at its repeatable mechanical home, antenna parallel to RA axis, secure and balance both axes. Register this position as zero and energize drivers?'):return
        self.base=None;self.verified=False;self.invalidate_preview()
        self.job('Register home',lambda link:link.home(self.cfg.copy()))

    def align(self):
        s=self.link.status
        if not s or not s['home'] or np.any(pulses(s)):return self.error('Register mechanical home and return to raw zero first')
        self.base=None;self.verified=False;cfg=self.cfg.copy()
        def done(data):
            self.base,spread,self.reference_field=data;self.home_info.setText(f'Home IMU spread {spread:.2f}° · Field {self.reference_field:.0f} raw counts. Verify alignment before tracking.')
            self.log('IMU home orientation recorded')
        self.job('Read stationary IMU',lambda link:link.collect(cfg),done)

    def verify(self):
        if self.base is None or not self.link.status or np.any(pulses(self.link.status)):return self.error('Read IMU at mechanical home first')
        if not self.confirm('Verification moves RA and DEC separately by the configured jog angle and returns each to home. Is the path clear?'):return
        self.verified=False;cfg=self.cfg.copy();base=self.base.copy();field=self.reference_field
        def done(errors):
            self.verified=True;self.home_info.setText('Verified rotation errors: '+', '.join(f'{x:.2f}°' for x in errors))
            self.log('Alignment motion verification passed')
        self.job('Verify alignment',lambda link:link.verify(base,cfg,field),done)

    def calibrate(self,cmd):
        if not self.confirm(f'Send IMU calibration command {cmd}? Follow your exact WT901C revision instructions. Motors must be released; no home registered.'):return
        self.job('IMU calibration '+cmd,lambda link:self.cal_command(link,cmd))

    @staticmethod
    def cal_command(link,cmd):
        s=link.exchange('CAL '+cmd,False)
        if s['err']:raise ValueError(f'IMU command rejected ({s["err"]})')
        return 'Command sent; verify IMU response according to its manual'

    def move(self,path,name):
        cfg=self.cfg.copy();self.invalidate_preview()
        if self.confirm(f'{name}? Ensure clear travel, then motion begins in about three seconds.'):
            self.job(name,lambda link:link.motion(path,cfg))

    def jog(self,axis,direction):
        try:
            s=self.link.status
            if not s or not s['home']:raise ValueError('Register home first')
            current=pulses(s);goal=current.copy();goal[axis]+=round(direction*self.jog_size.value()*mount.scale(self.cfg)[axis])
            self.move(mount.move(goal,current,self.cfg),'Manual jog')
        except ValueError as ex:self.error(ex)

    def goto(self):
        try:
            if not self.verified or self.base is None or not self.link.status:raise ValueError('Verify alignment first')
            self.move(mount.goto(self.goto_az.value(),self.goto_el.value(),pulses(self.link.status),self.base,self.cfg),'Move to coordinates')
        except ValueError as ex:self.error(ex)

    def return_home(self):
        try:
            if not self.link.status or not self.link.status['home']:raise ValueError('Mechanical home not registered')
            self.move(mount.move([0,0],pulses(self.link.status),self.cfg),'Return home')
        except ValueError as ex:self.error(ex)

    def settings_available(self):
        return (self.link.address is None and not self.link.status
                and not self.link.busy and self.pending is None)

    def form_config(self):
        """Read editable mount settings without changing the active configuration."""
        c=self.cfg.copy()
        for k,b in self.fields.items():c[k]=b.value()
        for k in ('rate','accel','hours','max_age_hours','ra_sign','dec_sign'):c[k]=int(c[k])
        c.update(ip=self.ip.text().strip(),port=int(self.port.value()),return_home=self.auto_home.isChecked())
        return c

    def profiles(self):
        saved=self.cfg.get('profiles',{})
        if not isinstance(saved,dict) or not all(isinstance(n,str) and isinstance(v,dict) for n,v in saved.items()):
            raise ValueError('Saved profiles in config.json are invalid.')
        return saved

    def populate_profiles(self):
        self.profile_combo.blockSignals(True)
        self.profile_combo.clear()
        active=self.cfg.get('active_profile')
        try:
            for name in sorted(self.profiles(),key=str.casefold):
                self.profile_combo.addItem(name,name)
            self.profile_combo.setCurrentIndex(self.profile_combo.findData(active) if active else -1)
            self.profile_status.setText(f'Active: {active}' if active else 'Current settings (unnamed)')
        except ValueError as ex:self.profile_status.setText(str(ex))
        self.profile_combo.blockSignals(False)
        self.refresh_profile_buttons()

    def refresh_profile_buttons(self,*_):
        available=self.settings_available()
        self.profile_combo.setEnabled(available and self.profile_combo.count()>0)
        self.profile_load_btn.setEnabled(available and self.profile_combo.currentIndex()>=0)

    def apply_settings(self,c,update_form=False):
        """Save the complete active config atomically, retaining global UI preferences."""
        mount.save_config(c)
        self.cfg=c
        if update_form:
            for k,b in self.fields.items():b.setValue(c[k])
            self.ip.setText(c['ip']);self.port.setValue(c['port'])
            self.auto_home.setChecked(c['return_home'])
            self.location_info.setText('Location loaded from saved settings.')
        self.profile_name.setText(str(c.get('active_profile') or ''))
        self.populate_profiles()
        # The previous solution belongs to the old location/geometry.
        self.base=None;self.verified=False;self.passes=[];self.pass_table.setRowCount(0)
        self.invalidate_preview();self.reset_live()

    def save(self):
        if not self.settings_available():return self.error('Disconnect and wait for calculations before saving settings.')
        try:
            c=self.form_config()
            mount.validate_config(c)
            name=self.profile_name.text().strip()
            saved=dict(self.profiles())
            if name:
                existing=next((k for k in saved if k.casefold()==name.casefold()),None)
                if existing is not None:
                    answer=W.QMessageBox.warning(self,'Overwrite saved settings',
                        f'A profile named "{existing}" already exists. Replace it with these settings?',
                        W.QMessageBox.StandardButton.Yes|W.QMessageBox.StandardButton.No,
                        W.QMessageBox.StandardButton.No)
                    if answer!=W.QMessageBox.StandardButton.Yes:return
                    name=existing
                # Save only mount and observer settings. Watchlist and display
                # preferences belong to the app, not an observing location.
                saved[name]={k:c[k] for k in mount.DEFAULT}
                c['active_profile']=name
            else:
                c.pop('active_profile',None)
            c['profiles']=saved
            self.apply_settings(c)
            self.log(f'Settings saved{": "+name if name else ""}; re-establish home and alignment')
        except (ValueError,OSError) as ex:self.error(ex)

    def load_profile(self):
        if not self.settings_available():return self.error('Disconnect and wait for calculations before loading settings.')
        name=self.profile_combo.currentData()
        if not name:return
        try:
            saved=self.profiles()[name]
            if any(k not in saved for k in mount.DEFAULT):
                raise ValueError('This profile is missing required settings.')
            form=self.form_config()
            if any(form[k]!=self.cfg[k] for k in mount.DEFAULT):
                if not self.confirm('There are unsaved settings. Discard these changes and load the selected profile?'):return
            c=self.cfg.copy();c.update({k:saved[k] for k in mount.DEFAULT})
            c['active_profile']=name
            self.apply_settings(c,update_form=True)
            self.log(f'Loaded settings: {name}; re-establish home and alignment')
        except (KeyError,ValueError,OSError) as ex:self.error(ex)

    def get_location(self):
        if self.location_running:
            self.location_cancel.set()
            self.location_info.setText('Cancelling location lookup…')
            return
        if not self.settings_available():return self.error('Disconnect and wait for calculations before looking up location.')
        if not self.confirm('Your browser will ask for location permission. Coordinates will be sent to Open-Meteo for terrain elevation. This needs Internet access and returns an estimate, not guaranteed exact GPS coordinates. Continue?'):return
        self.location_cancel.clear();self.location_running=True
        self.location_info.setText('Open your browser and allow location access.')
        self.location_btn.setText('Cancel location lookup')

        def work():
            try:return location_lookup.lookup(self.location_cancel),None
            except Exception as ex:return None,str(ex)

        def done(outcome):
            result,error=outcome
            self.location_running=False
            self.location_btn.setText('Get online location')
            if error or self.location_cancel.is_set():
                message='Location lookup cancelled.' if self.location_cancel.is_set() else error
                self.location_info.setText(message);self.log(message);return
            if not self.settings_available():
                self.location_info.setText('Disconnected settings are required. Location was not applied.');return
            if result.accuracy>100 and not self.confirm(
                    f'The browser reports an accuracy radius of about {result.accuracy:,.0f} m. Use this approximate location anyway?'):
                self.location_info.setText('Approximate location not applied.');return
            self.fields['latitude'].setValue(result.latitude)
            self.fields['longitude'].setValue(result.longitude)
            if result.elevation is not None:self.fields['elevation'].setValue(result.elevation)
            details=f'Estimated accuracy radius: {result.accuracy:,.0f} m. '
            details+=f'Terrain elevation: {result.elevation:.1f} m.' if result.elevation is not None else result.elevation_error
            self.location_info.setText(details+' Review and save settings.')
            self.log('Location fields updated; review the estimate and save settings.')

        self.data_job('Waiting for online location…',work,done)

    def show_log(self):
        d=W.QDialog(self);d.setWindowTitle('Session log');d.resize(750,500);v=W.QVBoxLayout(d)
        box=W.QPlainTextEdit();box.setReadOnly(True)
        box.setPlainText(LOG.read_text(encoding='utf-8')[-100000:] if LOG.exists() else '\n'.join(self.log_lines));v.addWidget(box);d.exec()

    def refresh(self):
        while not self.link.events.empty():
            kind,data=self.link.events.get_nowait()
            if kind=='result':
                name,value=data;cb=getattr(self,'job_callback',(None,None))
                if cb[0]==name and cb[1]:cb[1](value)
                else:self.log(name+' completed')
            elif kind in ('log','error'):self.log(data)
        if self.pending is not None and self.pending.done():
            f=self.pending;cb=self.pending_callback;self.pending=None
            try:cb(f.result())
            except Exception as ex:self.log(f'Calculation/download failed: {ex}')
        s=self.link.status
        if self.generation!=self.link.generation or not s or not s['home']:
            if self.base is not None:self.invalidate_preview()
            self.base=None;self.verified=False;self.generation=self.link.generation
        connected=s is not None;homed=connected and s['home'];idle=connected and not self.link.busy and not s['mode']
        ready=idle and homed and not s['fault'];aligned=bool(ready and self.verified)
        self.connection_status.setText('Connected' if connected else self.link.description)
        if connected:
            self.motion_status.setText(f'{MODES[s["mode"]]} · {FAULTS[s["fault"]]}' + ('' if s['commissioned'] else ' · Not commissioned'))
            voltage=s['mv']/1000;percent=max(0,min(100,round((voltage-10.5)/2.1*100)))
            self.battery.setText(f'{voltage:.2f} V · ~{percent}%'+(' · LOW' if voltage<10.9 else ''))
            a,d=pulses(s)/mount.scale(self.cfg);self.axes.setText(f'RA {a:+.3f}° ({s["ra"]} pulses)     DEC {d:+.3f}° ({s["dec"]} pulses)')
            r,p,y=[s[k]*180/32768 for k in ('roll','pitch','yaw')]
            self.imu_label.setText(f'IMU roll {r:.2f}° · pitch {p:.2f}° · yaw {y:.2f}° · age {s["imu_age"]} ms · field age {s["mag_age"]} ms')
            self.sky.mount_point=mount.pointing(pulses(s),self.base,self.cfg) if self.base is not None else None
        else:
            self.motion_status.setText('Unreferenced');self.battery.setText('Battery —');self.axes.setText('RA —     DEC —');self.imu_label.setText('IMU —');self.sky.mount_point=None
        self.track_axes.setText(self.axes.text())
        self.align_status.setText('Alignment verified' if self.verified else 'IMU read; verify' if self.base is not None else 'Not aligned')
        self.clock_label.setText('Clock: '+('NTP passed' if self.clock and self.clock.verdict()=='Passed' else 'manually confirmed' if self.clock_ok() else 'not verified / expired'))
        if self.link.track_start is not None:
            remaining=self.link.track_start-time.time();end=self.link.track_end-time.time()
            self.countdown.setText(f'Tracking starts in {remaining:.1f} s' if remaining>0 else f'Tracking ends in {max(0,end):.1f} s')
        else:self.countdown.setText('No scheduled pass')
        self.correction_status.setText(f'Active correction: {self.link.active_offset}' if self.link.active_offset is not None else 'Correction applies at preview or during active tracking')
        self.stop_btn.setEnabled(self.link.busy);self.estop_btn.setEnabled(connected)
        self.connect_btn.setEnabled(self.link.address is None and not self.location_running);self.disconnect_btn.setEnabled(self.link.address is not None)
        self.reset_btn.setEnabled(idle);self.register_btn.setEnabled(idle and not homed and s['commissioned'] and not s['fault'])
        self.align_btn.setEnabled(ready);self.verify_btn.setEnabled(ready and self.base is not None)
        self.home_btn.setEnabled(ready);self.goto_btn.setEnabled(aligned)
        for b in (self.ra_minus,self.ra_plus,self.dec_minus,self.dec_plus):b.setEnabled(ready)
        self.schedule_btn.setEnabled(aligned and self.preview is not None and self.preview[1] is not None and self.pending is None)
        self.apply_corr.setEnabled(self.link.track_start is not None and time.time()>=self.link.track_start)
        self.save_btn.setEnabled(self.settings_available())
        self.profile_name.setEnabled(self.settings_available())
        self.refresh_profile_buttons()
        self.location_btn.setEnabled(self.location_running or self.settings_available())
        for b in (self.predict_btn,self.preview_btn,self.download_btn,self.import_btn,self.single_btn):b.setEnabled(self.pending is None and not self.link.busy)
        self.clock_btn.setEnabled(self.pending is None)
        self.refresh_live()
        self.sky.update()

    def closeEvent(self,event):
        if self.link.busy and not self.confirm('Stop motion and close SatTracker?'):event.ignore();return
        self.timer.stop();self.location_cancel.set()
        self.link.shutdown();self.pool.shutdown(wait=False,cancel_futures=True)
        self.live_pool.shutdown(wait=False,cancel_futures=True);event.accept()


def configure_style(app):
    app.setStyle('Fusion')
    pal=G.QPalette()
    colors={
        'Window':'#ffffff','Base':'#ffffff','AlternateBase':'#f5f8fa',
        'WindowText':'#181c20','Text':'#181c20','ButtonText':'#181c20',
        'Button':'#f3f5f7','Highlight':'#d6e8fa','HighlightedText':'#172f46',
        'Mid':'#aab4bd','Dark':'#858f99','Light':'#ffffff',
        'ToolTipBase':'#fffef3','ToolTipText':'#161616'
    }
    for role,color in colors.items():
        pal.setColor(getattr(G.QPalette.ColorRole,role),G.QColor(color))
    app.setPalette(pal)
    app.setStyleSheet("""
        QWidget {font-size:12px;}
        QGroupBox {font-weight:600; margin-top:12px; border:1px solid #aeb8c2; border-radius:3px;}
        QGroupBox::title {subcontrol-origin:margin;left:8px;padding:0 4px;background:white;}
        QPushButton {padding:6px; background:#f3f5f7; border:1px solid #a9b5bf; border-radius:3px;}
        QPushButton:hover {background:#e8f0f7;border-color:#7896ad;}
        QPushButton:pressed {background:#d6e7f6;}
        QPushButton:disabled {background:#f4f4f4;color:#9da3a8;border-color:#d4d8dc;}
        QPushButton:focus, QLineEdit:focus {
            border:1px solid #4586b7;
        }
        QPushButton#emergencyStop {background:#b82d2d;color:white;font-weight:bold;padding:7px;border-color:#922222;}
        QPushButton#emergencyStop:hover {background:#a52323;}
        QPushButton#emergencyStop:disabled {background:#e3b4b4;color:#fff;border-color:#c99595;}
        QLineEdit {
            background:white;border:1px solid #abb7c1;border-radius:3px;padding:4px;
        }
        QComboBox QAbstractItemView {background:white;color:#18212a;border:1px solid #8e9da9;
            selection-background-color:#d6e8fa;selection-color:#172f46;outline:0;}
        QTableWidget {background:white;alternate-background-color:#f5f8fa;
            border:1px solid #aeb8c2;gridline-color:#dce2e7;selection-background-color:#d6e8fa;
            selection-color:#172f46;}
        QHeaderView::section {background:#edf1f4;color:#20262c;padding:5px;
            border:0;border-right:1px solid #c8d0d7;border-bottom:1px solid #b1bdc6;}
        QTabWidget::pane {border:1px solid #a9b5bf;top:-1px;}
        QTabBar::tab {padding:8px 18px;background:#eff2f5;border:1px solid #a9b5bf;
            border-bottom:1px solid #a9b5bf;margin-right:2px;border-top-left-radius:3px;border-top-right-radius:3px;}
        QTabBar::tab:selected {background:white;border-bottom:2px solid #397caf;}
        QTabBar::tab:hover:!selected {background:#e3edf5;}
        QScrollArea {border:1px solid #c6cfd6;background:white;}
        QMenu {background:white;border:1px solid #8e9da9;}
        QMenu::item:selected {background:#d6e8fa;color:#172f46;}
    """)


def main():
    app=W.QApplication(sys.argv);configure_style(app)
    win=Window();win.show();sys.exit(app.exec())


if __name__=='__main__':main()
