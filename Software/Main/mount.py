"""All angles are degrees; motor coordinates are signed pulses from physical home.

Home geometry: antenna (+Z) parallel to the RA shaft; +X is the direction
of positive geometric DEC deflection at RA=0; +Y completes a right-handed
frame. Rz(RA) @ Ry(DEC) describes both axes, including antenna roll.
World coordinates are true East, North, Up (ENU).
"""
import json
from pathlib import Path
import math
import numpy as np

DT = 0.1
MAX_RATE = 6600
MAX_ACCEL = 1500
CONFIG = Path(__file__).with_name('config.json')
DEFAULT = dict(latitude=46.3376, longitude=13.5525, elevation=454.,
               ip='192.168.4.1', port=5000, ra_ppd=2880., dec_ppd=2880.,
               ra_sign=-1, dec_sign=1, ra_min=-10., ra_max=10.,
               dec_min=-10., dec_max=10., rate=6600, accel=1500,
               declination=0., imu_yaw_offset=0., sensor_roll=0.,
               sensor_pitch=0., sensor_yaw=0., min_elevation=10.,
               hours=24, max_age_hours=48, verify_angle=5.,
               verify_tolerance=3., return_home=False)


def load_config():
    cfg = DEFAULT.copy()
    if CONFIG.exists():
        cfg.update(json.loads(CONFIG.read_text(encoding='utf-8')))
    validate_config(cfg)
    return cfg


def validate_config(c):
    for k in DEFAULT:
        if isinstance(DEFAULT[k], (int, float)) and not isinstance(DEFAULT[k], bool):
            if not isinstance(c[k], (int, float)) or not math.isfinite(c[k]):
                raise ValueError(f'Invalid {k}')
    if not (-90 <= c['latitude'] <= 90 and -180 <= c['longitude'] <= 180 and -500 <= c['elevation'] <= 10000):
        raise ValueError('Invalid observer coordinates')
    if not (100 <= c['ra_ppd'] <= 100000 and 100 <= c['dec_ppd'] <= 100000):
        raise ValueError('Invalid pulses per degree')
    if c['ra_sign'] not in (-1, 1) or c['dec_sign'] not in (-1, 1):
        raise ValueError('Directions must be +1 or -1')
    if not 100 <= c['rate'] <= MAX_RATE or not 100 <= c['accel'] <= MAX_ACCEL:
        raise ValueError('Speed/acceleration must be within firmware maxima')
    if not 0 <= c['min_elevation'] <= 85 or not 1 <= c['hours'] <= 72 or not 1 <= c['max_age_hours'] <= 168:
        raise ValueError('Invalid pass settings')
    if not 1 <= c['verify_angle'] <= 20 or not .1 <= c['verify_tolerance'] <= 10:
        raise ValueError('Invalid alignment verification settings')
    for axis in ('ra', 'dec'):
        if not -180 <= c[axis+'_min'] < 0 < c[axis+'_max'] <= 180:
            raise ValueError('Each travel range must include home')
    if max(abs(x) for x in bounds(c)) > 10000000:
        raise ValueError('Pulse limits exceed firmware range')
    if not 1 <= c['port'] <= 65535:
        raise ValueError('Invalid port')


def save_config(c):
    validate_config(c)
    tmp = CONFIG.with_suffix('.tmp')
    tmp.write_text(json.dumps(c, indent=2)+'\n', encoding='utf-8')
    tmp.replace(CONFIG)


def scale(c):
    return np.array([c['ra_ppd'], c['dec_ppd']])


def signs(c):
    return np.array([c['ra_sign'], c['dec_sign']])


def bounds(c):
    return (math.ceil(c['ra_min']*c['ra_ppd']), math.floor(c['ra_max']*c['ra_ppd']),
            math.ceil(c['dec_min']*c['dec_ppd']), math.floor(c['dec_max']*c['dec_ppd']))


def rx(a):
    a = np.radians(a); s, c = np.sin(a), np.cos(a)
    return np.array([[1,0,0],[0,c,-s],[0,s,c]])


def ry(a):
    a = np.radians(a); s, c = np.sin(a), np.cos(a)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])


def rz(a):
    a = np.radians(a); s, c = np.sin(a), np.cos(a)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])


def euler(roll, pitch, yaw):
    return rz(yaw) @ ry(pitch) @ rx(roll)


def imu_basis(angles, c):
    """WIT 9-axis ZYX output, assumed sensor -> magnetic ENU.
    Default mounting: sensor +X along antenna, +Y toward geometric DEC+,
    +Z toward the complementary direction. Confirm this convention on hardware.
    Declination is east-positive. Mount offsets are an extra body rotation.
    """
    r,p,y = angles
    axes = np.array([[0,0,1],[1,0,0],[0,1,0]])
    offset = euler(c['sensor_roll'], c['sensor_pitch'], c['sensor_yaw'])
    return rz(c['imu_yaw_offset']-c['declination']) @ euler(r,p,y) @ offset @ axes


def rotation_error(a,b):
    return float(np.degrees(np.arccos(np.clip((np.trace(a.T@b)-1)/2,-1,1))))


def average_basis(samples, cfg, max_spread=1.5):
    if len(samples) < 8:
        raise ValueError('Need at least eight independent fresh IMU samples')
    matrices = [imu_basis(a,cfg) for a in samples]
    u,_,v = np.linalg.svd(np.mean(matrices,axis=0))
    mean = u @ np.diag([1,1,np.linalg.det(u@v)]) @ v
    spread = max(rotation_error(mean,a) for a in matrices)
    if spread > max_spread:
        raise ValueError(f'IMU readings unstable ({spread:.1f}°); check vibration/interference')
    return mean, spread


def orientation(pulses, base, cfg):
    a,d = np.asarray(pulses)/scale(cfg)*signs(cfg)
    return base @ rz(a) @ ry(d)


def vector(az, alt):
    a,h = np.radians(az),np.radians(alt)
    return np.stack([np.sin(a)*np.cos(h),np.cos(a)*np.cos(h),np.sin(h)],axis=-1)


def az_alt(v):
    x,y,z = np.asarray(v).T
    return np.degrees(np.arctan2(x,y))%360, np.degrees(np.arctan2(z,np.hypot(x,y)))


def pointing(pulses, base, cfg):
    return az_alt(orientation(pulses,base,cfg)[:,2])


def calibration_factor(steps, degrees):
    if abs(degrees) < .1 or steps == 0:
        raise ValueError('Measure a nonzero rotation')
    return abs(steps/degrees)


def candidates(az,alt,base,cfg):
    """All continuous single-pier branches; never flip within a pass."""
    local = np.atleast_2d(vector(az,alt)) @ base
    radial = np.hypot(local[:,0],local[:,1])
    a = np.degrees(np.unwrap(np.arctan2(local[:,1],local[:,0])))
    d = np.degrees(np.arctan2(radial,local[:,2]))
    # Near the RA pole azimuth is underdetermined. Keep prior RA for exact pole.
    for i in np.flatnonzero(radial < 1e-8):
        a[i] = a[i-1] if i else (a[1] if len(a)>1 else 0)
    for branch in (0,1):
        aa = a + 180*branch
        dd = d * (1 if branch==0 else -1)
        center = round(float(np.mean(aa))/360)
        for turn in range(center-2,center+3):
            angles = np.column_stack((aa-360*turn,dd))
            yield np.rint(angles*scale(cfg)*signs(cfg)).astype(np.int64)


def delta_limits(cfg):
    return min(MAX_RATE, cfg['rate'])*DT, min(MAX_ACCEL,cfg['accel'])*DT**2+2


def validate(path,cfg,rest=True):
    p = np.asarray(path)
    if p.ndim != 2 or p.shape[1]!=2 or len(p)<2 or not np.isfinite(p).all():
        raise ValueError('Invalid trajectory')
    if np.any(p != np.rint(p)):
        raise ValueError('Noninteger positions')
    lo1,hi1,lo2,hi2 = bounds(cfg)
    if np.any(p < [lo1,lo2]) or np.any(p > [hi1,hi2]):
        raise ValueError('Travel limit')
    d = np.diff(p,axis=0)
    speed,acc = delta_limits(cfg)
    if np.max(np.abs(d)) > speed+1e-9:
        raise ValueError('Speed limit')
    changes = np.diff(d,axis=0,prepend=np.zeros((1,2)),append=np.zeros((1,2))) if rest else np.diff(d,axis=0)
    if len(changes) and np.max(np.abs(changes)) > acc+1e-9:
        raise ValueError('Acceleration limit')
    return p.astype(np.int64)


def bridge(a,b,cfg,v0=None,v1=None):
    """Cubic Hermite path with integer samples at exactly 100 ms.
    Iterate duration until the firmware's discrete constraints hold.
    """
    a,b = np.asarray(a,dtype=float),np.asarray(b,dtype=float)
    v0 = np.zeros(2) if v0 is None else np.asarray(v0,dtype=float)
    v1 = np.zeros(2) if v1 is None else np.asarray(v1,dtype=float)
    n = max(3,math.ceil(max(1.7*np.max(abs(b-a))/cfg['rate'], math.sqrt(8*np.max(abs(b-a))/cfg['accel']), 3*max(np.max(abs(v0)),np.max(abs(v1)))/cfg['accel'])/DT))
    for _ in range(25):
        if n>18000: break
        u = np.linspace(0,1,n+1)[:,None]; T=n*DT
        p = np.rint(a+(b-a)*u*u*(3-2*u)+T*u*(1-u)*((1-u)*v0-u*v1)).astype(np.int64)
        try:
            validate(p,cfg,rest=False)
            d = np.diff(p,axis=0); _,lim=delta_limits(cfg)
            if max(np.max(abs(d[0]-v0*DT)),np.max(abs(d[-1]-v1*DT)))>lim:
                raise ValueError('Transition acceleration')
            return p
        except ValueError as ex:
            if str(ex)=='Travel limit': raise
            n = max(n+1,math.ceil(n*1.18))
    raise ValueError('Cannot generate safe slew')


def move(target,current,cfg):
    return validate(bridge(current,target,cfg),cfg)


def goto(az,alt,current,base,cfg):
    if not 0<=alt<=90: raise ValueError('Elevation must be 0–90°')
    options=[]
    for target in candidates([az],[alt],base,cfg):
        try: options.append(move(target[0],current,cfg))
        except ValueError: pass
    if not options: raise ValueError('Coordinates outside safe travel')
    return min(options,key=len)


def make_plan(az,alt,current,base,cfg,offset=(0,0)):
    """One fixed branch, checked preposition, pass, and normal deceleration.
    Start and final speed zero; lead is time from initial slew to tracking.
    """
    az,alt = np.asarray(az)+offset[0],np.asarray(alt)+offset[1]
    if len(az)<2 or np.any(alt<0) or np.any(alt>90): raise ValueError('Invalid or below-horizon corrected trajectory')
    options=[]; reasons=[]
    for mid in candidates(az,alt,base,cfg):
        try:
            validate(mid,cfg,rest=False)
            v0=(mid[1]-mid[0])/DT; v1=(mid[-1]-mid[-2])/DT
            first=bridge(current,mid[0],cfg,v1=v0)
            # Natural deceleration travels a little beyond last tracking point.
            seconds=max(0.5,float(np.max(abs(v1)))/(.7*cfg['accel']))
            n=math.ceil(seconds/DT); t=np.arange(1,n+1)[:,None]*DT; T=n*DT
            tail=np.rint(mid[-1]+v1*(t-t*t/(2*T))).astype(np.int64)
            path=validate(np.vstack([first[:-1],mid,tail]),cfg)
            options.append(dict(path=path,lead=len(first)-1,count=len(mid),tail=len(tail),mid=mid,offset=tuple(offset)))
        except ValueError as ex: reasons.append(str(ex))
    if not options: raise ValueError('No feasible branch: '+', '.join(sorted(set(reasons))))
    return min(options,key=lambda o: (o['lead'],np.max(abs(o['path']))))


def correct_plan(plan,az,alt,base,cfg,new_offset,first_unsent):
    """Blend only not-yet-buffered positions. Never alter queued timestamps.
    The remaining pass must admit the same continuous motor branch and stop.
    """
    old=plan['path']; lead=plan['lead']; count=plan['count']; end=lead+count
    if first_unsent<lead or end-first_unsent<35:
        raise ValueError('Correction requires active tracking with at least 3.5 s remaining')
    if np.any(np.asarray(alt)+new_offset[1]<0) or np.any(np.asarray(alt)+new_offset[1]>90):
        raise ValueError('Corrected pointing outside sky')
    # Match the existing physical branch at the first unsent sample.
    j=first_unsent-lead
    branches=list(candidates(np.asarray(az)+new_offset[0],np.asarray(alt)+new_offset[1],base,cfg))
    desired=min(branches,key=lambda m: np.linalg.norm(m[j]-old[first_unsent]))
    for blend in (30,50,80,120):
        if end-first_unsent<blend+5: continue
        p=old.copy(); u=np.minimum(1,np.arange(end-first_unsent)/blend)[:,None]; w=u*u*(3-2*u)
        p[first_unsent:end]=np.rint(old[first_unsent:end]*(1-w)+desired[j:]*w).astype(np.int64)
        v=(p[end-1]-p[end-2])/DT
        n=len(p)-end
        t=np.arange(1,n+1)[:,None]*DT; T=n*DT
        p[end:]=np.rint(p[end-1]+v*(t-t*t/(2*T))).astype(np.int64)
        try: return dict(plan,path=validate(p,cfg),offset=tuple(new_offset))
        except ValueError: pass
    raise ValueError('Correction would exceed movement limits; reduce offset or stop first')
