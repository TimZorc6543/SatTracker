"""Offline orbital catalogue, Skyfield propagation and pass prediction.
No network calls unless the user explicitly updates/imports orbital data.
"""
from datetime import datetime, timedelta, timezone
from pathlib import Path
from urllib.request import urlopen, Request
from urllib.parse import urlencode
import json
import math
import numpy as np
from skyfield.api import EarthSatellite, load, wgs84

UTC = timezone.utc
TS = load.timescale(builtin=True)
DATA = Path(__file__).with_name('data')/'catalog.json'
GROUPS = {'Active satellites':'active','Amateur radio':'amateur','Space stations':'stations','Weather':'weather','CubeSats':'cubesat','NOAA':'noaa','GPS':'gps-ops'}


def now(): return datetime.now(UTC)


def observer(cfg):
    return wgs84.latlon(cfg['latitude'],cfg['longitude'],elevation_m=cfg['elevation'])


class Catalogue:
    def __init__(self,path=DATA):
        self.path=Path(path); self.records={}; self.objects={}
        if self.path.exists():
            doc=json.loads(self.path.read_text(encoding='utf-8'))
            if not isinstance(doc,dict): raise ValueError('Invalid cached catalogue')
            self.records=doc

    def entries(self,query=''):
        q=query.casefold().strip()
        return sorted(((key,r.get('OBJECT_NAME',r.get('name',key))) for key,r in self.records.items()
                       if not q or q in key or q in r.get('OBJECT_NAME',r.get('name',key)).casefold()),
                      key=lambda pair: pair[1].casefold())

    def get(self,key):
        key=str(key)
        if key not in self.objects:
            r=self.records[key]
            if 'tle1' in r:
                self.objects[key]=EarthSatellite(r['tle1'],r['tle2'],r['name'],TS)
            else: self.objects[key]=EarthSatellite.from_omm(TS,r)
        return self.objects[key]

    def download(self,group=None,norad=None):
        if norad is not None:
            if not str(norad).isdigit() or not 1<=int(norad)<=999999999: raise ValueError('Invalid NORAD ID')
            params={'CATNR':int(norad)}
        else:
            if group not in GROUPS.values(): raise ValueError('Unknown catalogue group')
            params={'GROUP':group}
        params['FORMAT']='JSON'
        url='https://celestrak.org/NORAD/elements/gp.php?'+urlencode(params)
        request=Request(url,headers={'User-Agent':'SatTracker/1.0 (manual GP update)','Accept':'application/json'})
        with urlopen(request,timeout=35) as res:
            body=res.read(30_000_001)
        if len(body)>30_000_000: raise ValueError('Catalogue download exceeds 30 MB')
        rows=json.loads(body)
        if norad is not None and (not isinstance(rows,list) or len(rows)!=1 or int(rows[0]['NORAD_CAT_ID'])!=int(norad)):
            raise ValueError('Unexpected catalogue response')
        return self.merge(rows)

    def import_file(self,path):
        raw=Path(path).read_text(encoding='utf-8-sig')
        if raw.lstrip().startswith(('[','{')):
            rows=json.loads(raw)
            if isinstance(rows,dict):rows=[rows] if 'NORAD_CAT_ID' in rows else list(rows.values())
            return self.merge(rows)
        lines=[l.strip() for l in raw.splitlines() if l.strip()]; rows=[]; i=0
        while i<len(lines):
            name=lines[i] if not lines[i].startswith('1 ') else None
            if name is not None:i+=1
            if i+1>=len(lines) or not lines[i].startswith('1 ') or not lines[i+1].startswith('2 '):
                raise ValueError('Expected paired TLE lines (optional name)')
            sat=EarthSatellite(lines[i],lines[i+1],name or 'NORAD '+lines[i][2:7],TS)
            rows.append(dict(NORAD_CAT_ID=sat.model.satnum,name=sat.name,tle1=lines[i],tle2=lines[i+1]));i+=2
        return self.merge(rows)

    def merge(self,rows):
        if not isinstance(rows,list) or not rows: raise ValueError('No orbital records returned')
        fresh={}; objects={}; skipped=0
        for row in rows:
            try:
                key=str(int(row['NORAD_CAT_ID']))
                if 'tle1' in row: sat=EarthSatellite(row['tle1'],row['tle2'],row['name'],TS)
                else: sat=EarthSatellite.from_omm(TS,row)
                epoch=sat.epoch.utc_datetime()
                if sat.model.satnum!=int(key) or not 1957<=epoch.year<=2200: raise ValueError('Bad epoch/ID')
                if sat.at(sat.epoch).message: raise ValueError('Bad orbit')
                # Never overwrite newer cached orbital data with older imports.
                if key in self.records and epoch<self.get(key).epoch.utc_datetime(): skipped+=1; continue
                if key in objects and epoch<objects[key].epoch.utc_datetime(): skipped+=1; continue
                fresh[key]=dict(row,downloaded_utc=now().isoformat());objects[key]=sat
            except (KeyError,ValueError,TypeError,OverflowError,AttributeError): skipped+=1
        if not fresh:
            if skipped and self.records: return (0,skipped)
            raise ValueError('No valid new orbital records')
        new={**self.records,**fresh}; self.path.parent.mkdir(parents=True,exist_ok=True)
        tmp=self.path.with_suffix('.tmp'); tmp.write_text(json.dumps(new,separators=(',',':')),encoding='utf-8');tmp.replace(self.path)
        self.records=new;self.objects.update(objects)
        return len(fresh),skipped

    def info(self,key):
        s=self.get(key); m=s.model; epoch=s.epoch.utc_datetime()
        return dict(name=s.name,id=m.satnum,epoch=epoch,age_hours=(now()-epoch).total_seconds()/3600,
                    inclination=math.degrees(m.inclo), eccentricity=m.ecco,
                    period=2*math.pi/m.no_kozai, downloaded=self.records[str(key)].get('downloaded_utc','unknown'))


def fresh(sat,when,cfg):
    age=abs((when-sat.epoch.utc_datetime()).total_seconds())/3600
    if age>cfg['max_age_hours']:
        raise ValueError(f'Elements are {age:.1f} h from this pass; refresh orbital data (limit {cfg["max_age_hours"]} h)')


def positions(sat,cfg,when):
    t=TS.from_datetime(when)
    p=(sat-observer(cfg)).at(t); a,z,r=p.altaz()
    if not np.isfinite([a.degrees,z.degrees,r.km]).all(): raise ValueError('Invalid orbit propagation')
    return float(z.degrees),float(a.degrees),float(r.km)


def predict(sat,cfg,start=None):
    start=start or now(); end=start+timedelta(hours=cfg['hours']); threshold=cfg['min_elevation']; loc=observer(cfg)
    times,events=sat.find_events(loc,TS.from_datetime(start),TS.from_datetime(end),altitude_degrees=threshold)
    rise=start if positions(sat,cfg,start)[1]>=threshold else None
    peak=positions(sat,cfg,start)[1] if rise else None; rows=[]
    for t,event in zip(times,events):
        dt=t.utc_datetime()
        if event==0:rise,peak=dt,threshold
        elif event==1 and rise is not None:
            h=(sat-loc).at(t).altaz()[0].degrees;peak=max(peak,float(h))
        elif event==2 and rise is not None:
            if (dt-rise).total_seconds()>=1: rows.append(dict(start=rise,end=dt,peak=peak))
            rise=peak=None
    if rise is not None:
        h=positions(sat,cfg,end)[1]
        if h>=threshold-.01: rows.append(dict(start=rise,end=end,peak=max(peak,h)))
    return rows


def trajectory(sat,cfg,start,end):
    duration=(end-start).total_seconds(); n=int(math.floor(duration*10+1e-6))
    if n<10 or n>72000: raise ValueError('Trim to a tracking window between 1 second and 2 hours')
    seconds=np.arange(n+1)/10
    # Construct UTC times from a single datetime in Skyfield; avoids naive local clock.
    times=TS.from_datetime(start)+seconds/86400
    p=(sat-observer(cfg)).at(times); alt,az,dist=p.altaz()
    if not np.isfinite(np.array([az.degrees,alt.degrees,dist.km])).all():raise ValueError('Invalid orbit propagation')
    return dict(start=start,seconds=seconds,az=np.array(az.degrees),alt=np.array(alt.degrees),distance=np.array(dist.km))

# Read-only SNTP clock verification (from original SatTracker).
"""Read-only SNTP estimate. No authority to set the computer clock."""

import socket, struct, time
from dataclasses import dataclass

EPOCH = 2208988800


def encode(t):
    return struct.pack("!Q", int((t + EPOCH) * 2**32) % (2**64))


def decode(b, now):
    t = struct.unpack("!Q", b)[0] / 2**32 - EPOCH
    return t + round((now - t) / 2**32) * 2**32


@dataclass
class Sample:
    host: str
    offset: float
    delay: float
    wall: float
    mono: float

    def verdict(self):
        age = time.monotonic() - self.mono
        if age > 3600 or age < 0 or abs(time.time() - self.wall - age) > 0.05:
            return "Expired"
        if abs(self.offset) + self.delay / 2 > 0.100:
            return "Check Windows time"
        return "Passed"


def parse(host, b, t1, t4, mono):
    if (
        len(b) < 48
        or b[0] >> 6 == 3
        or b[0] & 7 != 4
        or (b[0] >> 3) & 7 not in (3, 4)
        or not 1 <= b[1] <= 15
        or b[24:32] != encode(t1)
        or not any(b[32:40])
        or not any(b[40:48])
    ):
        raise ValueError("Invalid or unsynchronized NTP reply")
    t2, t3 = decode(b[32:40], t4), decode(b[40:48], t4)
    d = t4 - t1 - (t3 - t2)
    if t3 < t2 or d < -0.001 or d > 1:
        raise ValueError("Unreliable timing")
    return Sample(host, (t2 - t1 + t3 - t4) / 2, max(0, d), t4, mono)


def check_clock():
    for host in ("time.cloudflare.com", "time.google.com"):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.settimeout(2)
                sock.connect((host, 123))
                m = time.monotonic()
                t = time.time()
                sock.send(b"\x23" + bytes(39) + encode(t))
                b = sock.recv(512)
                end = time.time()
                mono = time.monotonic()
                if abs((end - t) - (mono - m)) > 0.01:
                    continue
                return parse(host, b, t, end, mono)
        except (OSError, ValueError):
            continue
    raise ValueError("No valid NTP response. Check internet access and UDP port 123.")
