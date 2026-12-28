"""One worker owns the socket. GUI sends jobs, receives status and results.
A disconnected/rebooted controller never automatically resumes a trajectory.
"""
import queue
import socket
import threading
import time
import numpy as np
import mount

FIELDS = 'ms ra dec mv home mode fault queued seq commissioned rlo rhi dlo dhi imu_seq imu_age roll pitch yaw mag_seq mag_age mx my mz consumed err'.split()
FAULTS = ['OK','Emergency stop','Connection lost','Battery','Travel limit','Speed/acceleration','Buffer underrun','Timer','Protocol']
MODES = ['Idle','Scheduled','Moving','Braking']


def parse_status(raw):
    parts=raw.split()
    if len(parts)!=1+len(FIELDS) or parts[0]!='ST1':
        raise ValueError('Wrong firmware or invalid status')
    s=dict(zip(FIELDS,map(int,parts[1:])))
    if not (0<=s['mode']<=3 and 0<=s['fault']<len(FAULTS) and 0<=s['queued']<=63 and s['home'] in (0,1)):
        raise ValueError('Bad status values')
    return s


def pulses(s): return np.array([s['ra'],s['dec']],dtype=np.int64)


class Cancelled(Exception): pass


class Link:
    def __init__(self):
        self.status=None; self.generation=0; self.address=None
        self.sock=None; self.incoming=b''; self.events=queue.Queue(); self.jobs=queue.Queue()
        self.corrections=queue.Queue(); self.stop_flag=threading.Event(); self.estop_flag=threading.Event()
        self.closed=threading.Event(); self.busy=False; self.description='Disconnected'
        self.track_start=None; self.track_end=None; self.active_offset=None
        self.thread=threading.Thread(target=self.run,daemon=True); self.thread.start()

    def connect(self,ip,port): self.address=(ip,int(port))
    def disconnect(self):
        self.address=None
        if self.busy: self.estop_flag.set()

    def shutdown(self):
        self.disconnect(); self.closed.set()
        if self.busy:self.estop_flag.set()
        self.thread.join(1.5)

    def event(self,kind,value): self.events.put((kind,value))

    def submit(self,label,fn):
        if not self.status or self.busy: raise ValueError('Connect to an idle controller first')
        self.busy=True; self.description=label; self.stop_flag.clear()
        self.jobs.put((label,fn))

    def stop(self): self.stop_flag.set()
    def estop(self): self.estop_flag.set()
    def correction(self,offset): self.corrections.put(tuple(offset))

    def exchange(self,command,check=True):
        self.sock.sendall((command+'\n').encode('ascii'))
        while b'\n' not in self.incoming:
            part=self.sock.recv(512)
            if not part:raise OSError('Controller closed connection')
            self.incoming+=part
            if len(self.incoming)>2048:raise ValueError('Invalid controller response')
        raw,self.incoming=self.incoming.split(b'\n',1)
        s=parse_status(raw.decode('ascii')); self.status=s
        if check and (s['err'] or s['fault']):
            reason=FAULTS[s['fault']] if s['fault'] else f'command rejected ({s["err"]})'
            raise ValueError(f'{command.split()[0]}: {reason}')
        return s

    def close_socket(self):
        if self.sock:
            try:self.sock.close()
            except OSError:pass
        self.sock=None; self.status=None; self.incoming=b''

    def interrupts(self):
        if self.estop_flag.is_set():
            self.estop_flag.clear(); self.stop_flag.clear()
            self.exchange('ESTOP',False); raise Cancelled('Emergency stop — home lost')
        if self.stop_flag.is_set() or self.address is None:
            self.stop_flag.clear(); self.exchange('STOP',False)
            limit=time.monotonic()+15
            while self.status['mode'] and time.monotonic()<limit:
                if self.estop_flag.is_set():
                    self.estop_flag.clear();self.exchange('ESTOP',False);break
                time.sleep(.1);self.exchange('S',False)
            if self.status['mode']:self.exchange('ESTOP',False)
            raise Cancelled('Stopped')

    def run(self):
        while not self.closed.is_set():
            if self.address is None:
                self.close_socket();self.description='Disconnected';time.sleep(.12);continue
            if not self.sock:
                try:
                    self.sock=socket.create_connection(self.address,timeout=.8);self.sock.settimeout(.75)
                    self.sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
                    self.exchange('S',False);self.generation+=1;self.event('log','Controller connected')
                    self.description='Connected'
                except (OSError,ValueError) as ex:
                    self.close_socket();self.description='Reconnecting…';time.sleep(.8);continue
            try:
                if self.estop_flag.is_set():
                    self.estop_flag.clear();self.exchange('ESTOP',False);self.event('log','Emergency stop')
                if self.stop_flag.is_set() and not self.busy:
                    self.stop_flag.clear();self.exchange('STOP',False)
                try:label,fn=self.jobs.get(timeout=.13)
                except queue.Empty:
                    self.exchange('S',False);continue
                try:
                    self.event('log',label)
                    result=fn(self)
                    self.event('result',(label,result))
                except Cancelled as ex:self.event('error',str(ex))
                except (OSError,ValueError) as ex:
                    self.event('error',f'{label}: {ex}')
                    # An unexpected error while moving requires a latched stop.
                    if self.status and self.status['mode']:
                        try:self.exchange('ESTOP',False)
                        except (OSError,ValueError):pass
                    if isinstance(ex,OSError):raise
                finally:
                    self.busy=False;self.track_start=self.track_end=self.active_offset=None
                    self.description='Connected'
                    while not self.corrections.empty():self.corrections.get_nowait()
            except (OSError,ValueError) as ex:
                self.event('log',f'Connection lost: {ex}');self.close_socket();time.sleep(.3)
        if self.sock:
            try:
                if self.status and self.status['mode']:self.exchange('ESTOP',False)
            except (OSError,ValueError):pass
        self.close_socket()

    def home(self,cfg):
        return self.exchange('ZERO '+' '.join(str(int(x)) for x in (*mount.bounds(cfg),cfg['rate'],cfg['accel'])))

    def collect(self,cfg,seconds=2.5):
        samples=[]; fields=[]; seen=set(); mag_seen=set();until=time.monotonic()+seconds
        while time.monotonic()<until:
            self.interrupts();s=self.exchange('S')
            if s['mode']:raise ValueError('IMU alignment must be stationary')
            if s['imu_age']<500 and s['imu_seq'] not in seen:
                seen.add(s['imu_seq']);samples.append([s[k]*180/32768 for k in ('roll','pitch','yaw')])
            if s['mag_age']<500 and s['mag_seq'] not in mag_seen:
                mag_seen.add(s['mag_seq']);fields.append(np.linalg.norm([s[k] for k in ('mx','my','mz')]))
            time.sleep(.11)
        if len(fields)<3 or min(fields)<=0 or (max(fields)-min(fields))/np.median(fields)>.15:
            raise ValueError('Missing or unstable magnetic field: check IMU output and position')
        base,spread=mount.average_basis(samples,cfg)
        return base,spread,float(np.median(fields))

    def motion(self,path,cfg,start=None,plan=None,correction_data=None,clock_guard=None):
        path=mount.validate(path,cfg);s=self.exchange('S')
        if not s['commissioned'] or not s['home'] or s['mode'] or not np.array_equal(path[0],pulses(s)):
            raise ValueError('Home/position changed, mount not idle or commissioning incomplete')
        if tuple(s[k] for k in ('rlo','rhi','dlo','dhi'))!=mount.bounds(cfg):
            raise ValueError('Firmware limits differ; reset and register home')
        start=time.time()+3.0 if start is None else float(start)
        anchor=time.time()-time.monotonic();start_m=start-anchor
        if start_m-time.monotonic()<2.4: raise ValueError('Insufficient preposition time')
        if plan:
            self.track_start=start+plan['lead']*mount.DT
            self.track_end=self.track_start+(plan['count']-1)*mount.DT
            self.active_offset=plan['offset']
        while start_m-time.monotonic()>3.5:
            self.interrupts(); self.exchange('S')
            if abs(time.time()-time.monotonic()-anchor)>.12:
                raise ValueError('Computer clock changed while waiting')
            time.sleep(.15)
        self.interrupts();self.exchange('NEW');i=1;ended=False
        def put():
            nonlocal i
            s=self.exchange(f'P {i-1} {path[i,0]} {path[i,1]}')
            if s['seq']!=i:raise ValueError('Frame sequence mismatch')
            i+=1
        # Prefill at least two seconds when the path is long enough.
        while i<len(path) and i<=28:self.interrupts();put()
        if i==len(path):self.exchange('END');ended=True
        if clock_guard and not clock_guard():raise ValueError('Clock verification expired')
        before=time.monotonic();s=self.exchange('S');after=time.monotonic()
        if after-before>.25 or start_m-after<.25:raise ValueError('Network too slow for timed start')
        due=int(s['ms']+(start_m-(before+after)/2)*1000)&0xffffffff
        track=(-1,-1) if not plan else (max(0,plan['lead']),plan['lead']+plan['count']-1)
        self.exchange(f'GO {due} {track[0]} {track[1]}')
        while True:
            self.interrupts();s=self.exchange('S')
            if abs(time.time()-time.monotonic()-anchor)>.12:
                raise ValueError('Clock jumped during motion')
            if not s['mode']:
                if i!=len(path) or not np.array_equal(pulses(s),path[-1]):
                    raise ValueError('Unexpected trajectory termination')
                return 'Trajectory finished'
            if plan and correction_data and not self.corrections.empty():
                offset=self.corrections.get_nowait()
                try:
                    if s['consumed']<plan['lead']:raise ValueError('Wait until tracking starts')
                    az,alt,base=correction_data
                    updated=mount.correct_plan(plan,az,alt,base,cfg,offset,i)
                    plan=updated;path=plan['path'];self.active_offset=offset
                    self.event('log',f'Pointing correction accepted: {offset}')
                except ValueError as ex:self.event('error',f'Correction rejected: {ex}')
            while i<len(path) and s['queued']<38:
                self.interrupts();put();s=self.status
            if i==len(path) and not ended:self.exchange('END');ended=True
            time.sleep(.08)

    def verify(self,base,cfg,reference_field):
        angle=cfg['verify_angle'];errors=[]
        for axis in (0,1):
            target=np.zeros(2,dtype=np.int64);target[axis]=round(angle*mount.scale(cfg)[axis])
            for goal in (target,np.zeros(2,dtype=np.int64)):
                self.motion(mount.move(goal,pulses(self.exchange('S')),cfg),cfg)
                measured,spread,field=self.collect(cfg)
                error=mount.rotation_error(mount.orientation(goal,base,cfg),measured)
                errors.append(error)
                if error>cfg['verify_tolerance'] or abs(field/reference_field-1)>.25:
                    raise ValueError(f'Alignment check failed at {goal.tolist()}: {error:.1f}° or field changed. Inspect and return home manually.')
        return errors
