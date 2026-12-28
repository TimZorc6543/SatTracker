"""Optional location lookup using browser permission and online terrain data.

Only the loopback interface is served, during an explicit lookup. No location
is saved here. Coordinates are sent to Open-Meteo only for elevation lookup.
"""
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import queue
import secrets
import time
from urllib.parse import urlencode
from urllib.request import Request, urlopen
import webbrowser


PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>SatTracker location</title>
<style>body{font:16px system-ui;color:#17212a;max-width:530px;margin:60px auto;padding:16px}
button{font:inherit;padding:12px 22px;background:#edf4fa;border:1px solid #8196aa;border-radius:4px}
p{line-height:1.55}#status{color:#42586d}</style></head>
<body><h1>SatTracker location</h1>
<p>Allow your browser to estimate this device's position. SatTracker will use the
coordinates to request terrain elevation from Open-Meteo. Nothing is saved until
you save your settings in SatTracker.</p>
<button id="get">Get my location</button><p id="status">Waiting for your permission.</p>
<script>
const button = document.getElementById('get');
const status = document.getElementById('status');
async function send(data) {
  try {
    const response = await fetch(location.pathname, {
      method:'POST', headers:{'Content-Type':'application/json'},
      body:JSON.stringify(data)
    });
    if (!response.ok) throw new Error('Lookup is no longer active');
    status.textContent = 'Sent to SatTracker. Return to the application.';
  } catch (e) {
    status.textContent = 'SatTracker could not receive the result. Return to the app and try again.';
  }
}
button.addEventListener('click', () => {
  button.disabled = true;
  status.textContent = 'Getting position… Please allow location access if prompted.';
  if (!navigator.geolocation) { send({error:'Geolocation is unavailable in this browser.'}); return; }
  navigator.geolocation.getCurrentPosition(
    p => send({latitude:p.coords.latitude, longitude:p.coords.longitude, accuracy:p.coords.accuracy}),
    e => send({error:e.code === 1 ? 'Location permission denied. Enable browser and Windows location access.' :
      e.code === 3 ? 'Location request timed out.' : 'The device could not determine its position.'}),
    {enableHighAccuracy:true, maximumAge:0, timeout:30000}
  );
});
</script></body></html>"""


@dataclass(frozen=True)
class Location:
    latitude: float
    longitude: float
    accuracy: float
    elevation: float | None = None
    elevation_error: str = ''


def parse_position(data):
    if not isinstance(data, dict):
        raise ValueError('Invalid browser response.')
    if data.get('error'):
        raise ValueError(str(data['error'])[:200])
    try:
        lat, lon, accuracy = (float(data[key]) for key in ('latitude','longitude','accuracy'))
    except (KeyError, TypeError, ValueError, OverflowError):
        raise ValueError('Invalid location measurement.') from None
    if not all(map(math.isfinite, (lat,lon,accuracy))) or not (
        -90 <= lat <= 90 and -180 <= lon <= 180 and 0 <= accuracy <= 20_000_000
    ):
        raise ValueError('Location measurement outside valid range.')
    return Location(lat,lon,accuracy)


def terrain_elevation(lat, lon):
    params=urlencode({'latitude':f'{lat:.6f}', 'longitude':f'{lon:.6f}'})
    req=Request('https://api.open-meteo.com/v1/elevation?'+params,
                headers={'Accept':'application/json','User-Agent':'SatTracker/1.2'})
    with urlopen(req, timeout=10) as response:
        payload=json.loads(response.read(16384))
    metres=float(payload['elevation'][0])
    if not math.isfinite(metres) or not -500 <= metres <= 10000:
        raise ValueError('Invalid terrain elevation.')
    return metres


def lookup(cancel, timeout=90):
    """Wait for one permissioned browser response, then retrieve terrain elevation.
    Run in a worker; cancel is a threading.Event set by the GUI.
    """
    token='/locate/'+secrets.token_urlsafe(24)
    inbox=queue.Queue(maxsize=1)
    origin=''

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(4)

        def log_message(self, *_):
            pass  # do not log the token or location

        def respond(self, code, body, content_type='text/plain; charset=utf-8'):
            payload=body.encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type',content_type)
            self.send_header('Content-Length',str(len(payload)))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Referrer-Policy','no-referrer')
            self.send_header('Permissions-Policy','geolocation=(self)')
            self.send_header('Content-Security-Policy',
                "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                "connect-src 'self'; frame-ancestors 'none'; base-uri 'none'")
            self.end_headers()
            self.wfile.write(payload)

        def allowed(self):
            return self.path==token and self.headers.get('Host')==origin.split('://',1)[1]

        def do_GET(self):
            if not self.allowed():self.respond(404,'Not found');return
            self.respond(200,PAGE,'text/html; charset=utf-8')

        def do_POST(self):
            if not self.allowed() or self.headers.get('Origin')!=origin:
                self.respond(403,'Forbidden');return
            try:
                length=int(self.headers.get('Content-Length','0'))
                if not 0<length<=4096:raise ValueError('Invalid response length.')
                raw=json.loads(self.rfile.read(length))
                # Both a success and a browser error end this one-shot request.
                try:result=parse_position(raw)
                except ValueError as ex:result=ex
                inbox.put_nowait(result)
            except (ValueError,TypeError,queue.Full):
                self.respond(400,'Invalid or duplicate response');return
            self.respond(200,'Received')

    if cancel.is_set():raise ValueError('Location lookup cancelled.')
    with ThreadingHTTPServer(('127.0.0.1',0),Handler) as server:
        server.daemon_threads=True
        server.timeout=.25
        origin=f'http://127.0.0.1:{server.server_port}'
        if not webbrowser.open(origin+token,new=2):
            raise ValueError('Could not open your browser. Enter coordinates manually.')
        deadline=time.monotonic()+timeout
        while not cancel.is_set() and time.monotonic()<deadline:
            server.handle_request()
            try:result=inbox.get_nowait();break
            except queue.Empty:continue
        else:
            raise ValueError('Location lookup cancelled.' if cancel.is_set() else
                             'Location lookup timed out. Check browser permission and Internet access.')
    if isinstance(result,Exception):raise result
    if cancel.is_set():raise ValueError('Location lookup cancelled.')
    try:
        elevation=terrain_elevation(result.latitude,result.longitude)
        return Location(result.latitude,result.longitude,result.accuracy,elevation)
    except (OSError,ValueError,KeyError,IndexError,TypeError):
        # Keep the real coordinate fix, never substitute a guessed elevation.
        return Location(result.latitude,result.longitude,result.accuracy,None,
                        'Terrain elevation unavailable. Enter elevation manually.')
