"""Offline, read-only sky display. Does not select or control a tracking target."""
from dataclasses import dataclass
import numpy as np
from sgp4.api import SatrecArray, jday
from skyfield.sgp4lib import TEME
import satellites as sat


@dataclass(frozen=True)
class LiveSatellite:
    key: str
    name: str
    azimuth: float
    elevation: float
    distance: float
    age: float


class LiveSky:
    """One instance belongs to one background worker.

    Rebuild the vectorized SGP4 index only when the catalogue replaces its
    records dictionary. Never mutate the shared catalogue or its object cache.
    """
    def __init__(self):
        self.records = None
        self.models = {}
        self.array = None
        self.keys = []
        self.epochs = np.empty(0)
        self.names = []

    def prepare(self, records):
        if self.records is not records:
            self.records = records
            self.models = {}
            self.array = None
            self.keys = []
            self.names = []
            self.epochs = np.empty(0)

    def model(self, key):
        if key not in self.models:
            r = self.records[key]
            if 'tle1' in r:
                obj = sat.EarthSatellite(r['tle1'], r['tle2'], r['name'], sat.TS)
            else:
                obj = sat.EarthSatellite.from_omm(sat.TS, r)
            self.models[key] = obj
        return self.models[key]

    def watch(self, records, keys, cfg, when):
        self.prepare(records)
        rows = []
        for key in keys:
            try:
                obj = self.model(key)
                az, el, km = sat.positions(obj, cfg, when)
                age = abs((when - obj.epoch.utc_datetime()).total_seconds()) / 3600
                rows.append(LiveSatellite(key, obj.name, az, el, km, age))
            except (KeyError, ValueError, TypeError, OverflowError, AttributeError):
                continue
        # Above-horizon entries first; below-horizon entries remain in the list.
        return sorted(rows, key=lambda r: (r.elevation < 0, r.distance, r.key))

    def build_index(self):
        models, epochs = [], []
        for key in self.records:
            try:
                obj = self.model(key)
                epoch = obj.epoch.utc_datetime().timestamp()
                models.append(obj.model)
                epochs.append(epoch)
                self.keys.append(key)
                self.names.append(obj.name)
            except (KeyError, ValueError, TypeError, OverflowError, AttributeError):
                continue
        self.epochs = np.asarray(epochs)
        self.array = SatrecArray(models) if models else None

    def nearest(self, records, cfg, when, count):
        """Closest fresh objects above the geometric horizon by slant range."""
        self.prepare(records)
        if not records:
            return []
        if self.array is None:
            self.build_index()
        if self.array is None:
            return []
        t = sat.TS.from_datetime(when)
        instant = when.astimezone(sat.UTC)
        jd, fr = jday(instant.year, instant.month, instant.day, instant.hour,
                      instant.minute, instant.second + instant.microsecond / 1e6)
        errors, xyz, _ = self.array.sgp4(np.array([jd]), np.array([fr]))
        ages = np.abs(when.timestamp() - self.epochs) / 3600
        xyz = xyz[:, 0, :]
        good = (errors[:, 0] == 0) & np.isfinite(xyz).all(axis=1)
        good &= ages <= cfg['max_age_hours']
        ids = np.flatnonzero(good)
        if not len(ids):
            return []

        # SGP4 outputs TEME. Transform the observer-relative vectors to the
        # local north/east/up frame, matching Skyfield's topocentric altaz().
        loc = sat.observer(cfg)
        observer_teme = loc.at(t).frame_xyz(TEME).km
        gcrs = (xyz[ids] - observer_teme) @ TEME.rotation_at(t)
        local = gcrs @ loc.rotation_at(t).T
        km = np.linalg.norm(local, axis=1)
        alt = np.degrees(np.arctan2(local[:, 2], np.hypot(local[:, 0], local[:, 1])))
        az = np.degrees(np.arctan2(local[:, 1], local[:, 0])) % 360
        visible = np.flatnonzero((alt >= 0) & np.isfinite(km) & (km > 0))
        order = visible[np.argsort(km[visible], kind='stable')[:count]]
        return [LiveSatellite(self.keys[ids[i]], self.names[ids[i]],
                              float(az[i]), float(alt[i]), float(km[i]),
                              float(ages[ids[i]])) for i in order]
