"""Read-only cold-start evidence capture: samples engine/APU/electrical
datarefs every 5s so jet start failures can be diagnosed post-hoc."""
import json, time, urllib.request, urllib.parse, base64, os

API = 'http://127.0.0.1:8086/api/v3'
OUT = 'validation/jetstart-capture.jsonl'
NAMES = ['sim/cockpit2/electrical/battery_on', 'sim/cockpit2/electrical/bus_volts',
 'sim/cockpit/engine/APU_switch', 'sim/cockpit2/electrical/APU_N1_percent',
 'sim/cockpit2/electrical/APU_generator_on', 'sim/cockpit2/bleedair/actuators/apu_bleed',
 'sim/flightmodel2/engines/starter_is_running', 'sim/cockpit2/engine/actuators/mixture_ratio',
 'sim/cockpit2/engine/actuators/ignition_key', 'sim/flightmodel2/engines/N2_percent',
 'sim/flightmodel2/engines/N1_percent', 'sim/cockpit2/engine/actuators/fuel_pump_on',
 'sim/aircraft/view/acf_relative_path']

def resolve(name):
    try:
        d = json.load(urllib.request.urlopen(
            API + '/datarefs?filter[name]=' + urllib.parse.quote(name, safe=''), timeout=3))
        for r in d.get('data', []):
            if r['name'] == name:
                return r['id']
    except Exception:
        pass
    return None

def value(rid):
    try:
        d = json.load(urllib.request.urlopen(f'{API}/datarefs/{rid}/value', timeout=3))
        return d.get('data')
    except Exception:
        return None

ids = {}
while True:
    row = {'t': time.strftime('%H:%M:%S')}
    for n in NAMES:
        if n not in ids:
            ids[n] = resolve(n)
        rid = ids[n]
        if rid is None:
            continue
        v = value(rid)
        if isinstance(v, str):
            try:
                v = base64.b64decode(v).decode('utf-8', 'ignore').strip('\x00')
            except Exception:
                pass
        if isinstance(v, list):
            v = v[:4]
        key = n.split('/')[-1]
        row[key] = v
    try:
        with open(OUT, 'a', encoding='utf-8') as f:
            f.write(json.dumps(row) + '\n')
    except OSError:
        pass
    time.sleep(5)
