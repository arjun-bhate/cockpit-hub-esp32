"""
Cockpit Hub - dashboard (Marine Cockpit Control and Monitoring Panel: ESP32 Bench Prototype)

One file, in 8 numbered sections:
  1. Settings          2. Shared storage       3. Parsing and CSV logging
  4. Data sources (simulator / real ESP32)     5. Small HTML helpers
  6. Overview, Signals and Processing (live)          7. Analysis page
  8. Page layout

Run with the built-in simulator (no hardware):   python -m streamlit run dashboard.py
Run with the real board (close the Serial Monitor first):
    python -m streamlit run dashboard.py -- --port COM3

The line format is defined in data_dictionary.md.
"""
import argparse
import base64
import csv
import html as htmllib
import json
import math
import random
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import pandas as pd
import plotly.express as px
import plotly.graph_objects as go
import serial
import streamlit as st

# ==========================================================================
# 1. Settings
# ==========================================================================
parser = argparse.ArgumentParser()
parser.add_argument("--port", default=None, help="serial port, for example COM3; leave out for the simulator")
args, _ = parser.parse_known_args()          # ignore the arguments Streamlit adds itself

PORT = args.port
SIM = PORT is None
BAUD = 115200
DATA_DIR = Path(__file__).resolve().parent.parent / ("data_sim" if SIM else "data")

CHANNELS = {                                  # channel number: (name, icon)
    1: ("Nav light", "ti-bulb"),
    2: ("Anchor light", "ti-anchor"),
    3: ("Bilge pump motor", "ti-rotate-clockwise-2"),
    4: ("Horn", "ti-bell-ringing"),
}
SWITCH_LABELS = ["SW1 Nav", "SW2 Anchor", "SW3 Motor", "SW4 Horn button"]

# Limits
LIMIT_LATENCY_P95_MS = 30                     # switch-to-load latency, 95th percentile
LIMIT_CAL_ERR_PCT = 3                         # INA219 error against the multimeter
LIMIT_PEAK_A = 2.0                            # supply rating
WARN_CURRENT_A = 0.6                          # "High current" warning level (display only)

# CSV columns: the most useful ones first
EVT_COLS = ["time", "channel", "state", "source", "result", "latency_ms", "steady_a", "inrush_a",
            "base_a", "bus_v", "sag_v", "bounces", "bounce_ms", "seq", "run_id"]
TEL_COLS = ["time", "bus_v", "cur_a", "temp_c", "ldr", "night", "fuel_pct", "fuel_raw",
            "sw1", "sw2", "sw3", "sw4", "rly1", "rly2", "rly3", "rly4", "mode", "n", "run_id"]
CAL_COLS = ["time", "point", "meter_v", "meter_ma", "ina_v", "ina_ma", "err_pct_v", "err_pct_i",
            "notes", "run_id"]


# ==========================================================================
# 2. Shared storage (the reader thread writes, the page reads)
# ==========================================================================
class Store:
    def __init__(self):
        self.lock = threading.Lock()          # stops the thread and the page touching data together
        self.tel = deque(maxlen=600)          # last 600 telemetry rows (5 minutes)
        self.evt = deque(maxlen=200)          # last 200 events
        self.run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.status = "starting"
        self.last_rx = 0.0                    # time the last good line arrived
        self.lines_ok = 0
        self.bad_lines = 0
        self.tel_gaps = 0                     # telemetry lines missing (jump in n)
        self.evt_gaps = 0                     # events missing (jump in seq)
        self.last_n = None
        self.last_seq = None
        self.seen_first = False
        self.bytes_rx = 0                     # raw bytes received from the port (diagnostic)
        self.last_raw = ""                    # last raw line received (diagnostic)
        self.error = ""                       # last port error (diagnostic)

    def snapshot(self):
        with self.lock:
            return {"tel": list(self.tel), "evt": list(self.evt), "run_id": self.run_id,
                    "status": self.status, "last_rx": self.last_rx, "lines_ok": self.lines_ok,
                    "error": self.error, "bytes_rx": self.bytes_rx, "last_raw": self.last_raw,
                    "bad_lines": self.bad_lines, "tel_gaps": self.tel_gaps, "evt_gaps": self.evt_gaps}


# ==========================================================================
# 3. Parsing and CSV logging
# ==========================================================================
def parse_line(line):
    """Return a dict if the line is a valid message, otherwise None."""
    line = line.strip()
    if not line.startswith("{"):              # boot noise from the ESP32 starts with other text
        return None
    try:
        msg = json.loads(line)
    except json.JSONDecodeError:
        return None
    if not isinstance(msg, dict) or "t" not in msg:
        return None
    return msg


def now_str():
    d = datetime.now()
    return d.strftime("%Y-%m-%d %H:%M:%S.") + f"{d.microsecond // 1000:03d}"


def on_off(v):
    return "ON" if v else "OFF"


def log_csv(filename, columns, row):
    """Append one row to a CSV file. A new file gets a header and a marker so Excel reads it correctly."""
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    path = DATA_DIR / filename
    new_file = not path.exists() or path.stat().st_size == 0
    with open(path, "a", newline="", encoding="utf-8-sig" if new_file else "utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction="ignore")
        if new_file:
            writer.writeheader()
        writer.writerow(row)                  # a missing value becomes an empty cell


def handle(store, msg):
    """Process one valid message: update the store and write the CSV."""
    now = now_str()
    kind = msg["t"]
    with store.lock:
        if kind == "boot":
            store.last_n = None               # the ESP32 restarted, so its counters restart too
            store.last_seq = None

        elif kind == "tel":
            n = msg["n"]
            if store.last_n is not None and n > store.last_n + 1:
                store.tel_gaps += n - store.last_n - 1
            store.last_n = n
            store.tel.append(dict(msg, time=now))
            row = dict(msg, time=now, run_id=store.run_id, mode=msg.get("mode", "MAN"))
            for i in range(4):
                row[f"sw{i + 1}"] = on_off(msg["sw"][i])
                row[f"rly{i + 1}"] = on_off(msg["rly"][i])
            log_csv("telemetry.csv", TEL_COLS, row)

        elif kind == "evt":
            seq = msg["seq"]
            if store.last_seq is not None and seq > store.last_seq + 1:
                store.evt_gaps += seq - store.last_seq - 1
            store.last_seq = seq
            store.evt.append(dict(msg, time=now))
            row = dict(msg, time=now, run_id=store.run_id,
                       channel=CHANNELS.get(msg["ch"], ("?",))[0], state=on_off(msg["state"]),
                       source=msg.get("src"), result=msg.get("res"), latency_ms=msg.get("lat_ms"))
            log_csv("events.csv", EVT_COLS, row)

        store.lines_ok += 1
        store.last_rx = time.time()
        store.seen_first = True


# ==========================================================================
# 4. Data sources: simulator and real serial port
# ==========================================================================
def sim_lines():
    """Pretend to be the ESP32: yield JSON lines in exactly the format the firmware will use."""
    steady = {0: 0.018, 1: 0.009, 2: 0.310, 3: 0.030}      # amps per channel (index 0 = ch 1)
    sw = [0, 0, 0, 0]
    rly = [0, 0, 0, 0]
    drawing = [0.0, 0.0, 0.0, 0.0]                         # current each ON load really draws
    n = seq = stall = 0
    fuel = 78.0
    t0 = time.time()

    def ms():
        return int((time.time() - t0) * 1000)

    yield json.dumps({"t": "boot", "fw": "sim", "ms": 0})
    while True:
        time.sleep(0.5)
        n += 1
        ldr = int(2300 + 1700 * math.sin(2 * math.pi * (time.time() - t0) / 150))
        night = 1 if ldr < 1500 else 0

        if sw[3]:                                           # the horn is a push button: it releases itself
            sw[3] = 0
        elif random.random() < 0.25:
            i = random.randrange(4)
            sw[i] = 1 if i == 3 else 1 - sw[i]

        want = [sw[0], 1 if (sw[1] or night) else 0, sw[2], sw[3]]
        for i in range(4):
            if want[i] == rly[i]:
                continue
            seq += 1
            auto = (i == 1 and not sw[1])                   # anchor light changed because of the light level
            evt = {"t": "evt", "seq": seq, "us": ms() * 1000, "ch": i + 1, "state": want[i],
                   "src": "AUTO" if auto else "SW", "bounces": None if auto else random.randint(0, 6),
                   "bounce_ms": None if auto else round(random.uniform(0.2, 5.0), 2),
                   "lat_ms": None, "base_a": None, "inrush_a": None, "steady_a": None,
                   "bus_v": None, "sag_v": None, "res": "OK"}
            if want[i]:
                if i == 3 and random.random() < 0.15:       # horn wired badly: no current rise
                    evt["res"] = "NORISE"
                    drawing[i] = 0.0
                else:
                    drawing[i] = steady[i]
                    base = round(sum(drawing[k] for k in range(4) if rly[k] and k != i), 4)
                    evt.update(lat_ms=round(max(5, random.gauss(8 if auto else 12, 3)), 2), base_a=base,
                               inrush_a=round(steady[i] * random.uniform(1.2, 1.8), 4),
                               steady_a=steady[i], bus_v=round(random.gauss(4.97, 0.01), 3),
                               sag_v=round(random.uniform(0.02, 0.1), 3))
            rly[i] = want[i]
            yield json.dumps(evt)

        cur = sum(drawing[i] for i in range(4) if rly[i]) + random.gauss(0.02, 0.002)
        if rly[2] and stall == 0 and random.random() < 0.03:
            stall = 3                                       # motor stalls for a moment: high current
        if stall > 0:
            cur += 0.4
            stall -= 1
        fuel = fuel - random.uniform(0, 0.15) if fuel > 5 else 95.0
        yield json.dumps({"t": "tel", "n": n, "ms": ms(), "bus_v": round(4.98 - 0.25 * cur, 3),
                          "cur_a": round(cur, 4), "temp_c": round(30 + 6 * math.sin(n / 60), 2),
                          "ldr": ldr, "night": night, "fuel_raw": int(200 + fuel * 36),
                          "fuel_pct": round(fuel, 1), "sw": list(sw), "rly": list(rly),
                          "mode": "AUTO" if (night and not sw[1]) else "MAN"})


def serial_lines(port, store):
    """Yield lines from the ESP32; if the cable is unplugged, keep trying to reconnect."""
    while True:
        try:
            ser = serial.Serial()
            ser.port, ser.baudrate, ser.timeout = port, BAUD, 1
            ser.dtr = False                                 # do not pulse the ESP32 reset (EN) line when opening
            ser.rts = False
            ser.open()
            with ser:
                with store.lock:
                    store.status = "connected"
                while True:
                    raw = ser.readline()                    # waits up to 1 s for one full line
                    if raw:
                        text = raw.decode("utf-8", errors="ignore")
                        with store.lock:
                            store.bytes_rx += len(raw)
                            store.last_raw = text.strip()[:120]
                        yield text
        except (serial.SerialException, OSError) as exc:
            with store.lock:
                store.status = "reconnecting"
                store.error = str(exc)[:200]
            time.sleep(2)


def reader_loop(store, port):
    """Runs forever in a background thread."""
    lines = sim_lines() if port is None else serial_lines(port, store)
    if port is None:
        with store.lock:
            store.status = "simulator"
    for line in lines:
        msg = parse_line(line)
        if msg is None:
            if store.seen_first and line.strip():           # the ESP32 boot banner is not an error
                with store.lock:
                    store.bad_lines += 1
            continue
        try:
            handle(store, msg)
        except (KeyError, TypeError, IndexError):           # valid JSON but wrong fields
            with store.lock:
                store.bad_lines += 1


@st.cache_resource
def get_store():
    """Streamlit re-runs this file on every refresh; cache_resource makes this run only once."""
    store = Store()
    threading.Thread(target=reader_loop, args=(store, PORT), daemon=True).start()
    return store

# ==========================================================================
# 5. Small HTML helpers (the page is drawn as HTML so it can look the way we want)
# ==========================================================================
INK, MUTED, LINE, TILE, SURFACE, PAGE = "#12202E", "#66778A", "#E3E8ED", "#F5F7F9", "#FFFFFF", "#EDF0F3"
NAVY = "#0E2A47"
BLUE, ORANGE = "#1D6FB8", "#DB6418"          # chart series on white (palette validated, light mode)
ORANGE_ON_NAVY = "#E4791F"                   # temperature line on the navy card (validated against #0E2A47)
OK, WARN, BAD, COOL = "#1F9D6B", "#D9930D", "#D64545", "#2F7DD1"

CSS = """
<style>
@import url('https://cdn.jsdelivr.net/npm/@tabler/icons-webfont@3/dist/tabler-icons.min.css');
@import url('https://fonts.googleapis.com/css2?family=DM+Sans:wght@400;500;600;700&display=swap');
.stApp{background:#EDF0F3;color:#12202E}
header[data-testid="stHeader"],[data-testid="stToolbar"],[data-testid="stDecoration"],footer{display:none!important}
.block-container{padding:0.6rem 1rem 3rem!important;max-width:1180px}
[data-testid="stElementContainer"]:has(.hub-nav){position:sticky;top:0;z-index:100;background:#EDF0F3;padding:6px 0 10px}
.hub,.hub *{box-sizing:border-box;font-family:"DM Sans",Inter,"Segoe UI",Roboto,Helvetica,Arial,sans-serif;font-variant-numeric:tabular-nums}
.hub{color:#12202E;font-size:13px}
.hub .muted{color:#66778A;font-size:12px}
.hub i{font-size:17px;color:#66778A;line-height:1}
.hub-nav{display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap}
.hub .logo{display:flex;align-items:center;gap:9px;background:#fff;border-radius:999px;padding:6px 16px 6px 10px;font-size:16px;font-weight:700;box-shadow:0 1px 2px rgba(18,32,46,.06)}
.hub .tabs{display:flex;gap:2px;background:#fff;border-radius:999px;padding:4px;box-shadow:0 1px 2px rgba(18,32,46,.06)}
.hub .tabs a{text-decoration:none;color:#66778A;font-size:13px;font-weight:500;padding:6px 16px;border-radius:999px}
.hub .tabs a.on{background:#12202E;color:#fff}
.hub .sec{scroll-margin-top:70px;margin:26px 0 10px;display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px}
.hub .sec h2{margin:0;font-size:20px;font-weight:700;color:#12202E;letter-spacing:-.01em}
.hub .card{background:#fff;border-radius:22px;padding:18px;box-shadow:0 1px 2px rgba(18,32,46,.05)}
.hub .pill{font-size:12px;padding:3px 10px;border-radius:999px;display:inline-flex;align-items:center;gap:5px;white-space:nowrap;font-weight:600}
.hub .pill i{font-size:14px;color:inherit}
.hub .gn{background:#E3F5EC;color:#137A52}
.hub .rd{background:#FBE5E5;color:#B03030}
.hub .yl{background:#FCF0D6;color:#8A5A00}
.hub .gr{background:#EAEEF2;color:#55667A}
.hub .bl{background:#E3EEFA;color:#1D5FA0}
.hub .wh{background:#12202E;color:#fff}
.hub .grid2{display:grid;grid-template-columns:minmax(0,1fr) 34px minmax(0,1fr);gap:0}
.hub .col{display:flex;flex-direction:column;gap:8px}
.hub .head{margin-bottom:4px}
.hub .head b{font-size:16px;font-weight:700}
.hub .row{height:48px;background:#F5F7F9;border-radius:14px;display:flex;align-items:center;justify-content:space-between;padding:0 14px;gap:8px}
.hub .nm{display:flex;align-items:center;gap:9px;font-size:13px;font-weight:500}
.hub .arrow{height:48px;display:flex;align-items:center;justify-content:center}
.hub .arrow i{color:#B5C0CB;font-size:20px}
.hub .tile{background:#F5F7F9;border-radius:16px;padding:14px}
.hub .big{font-size:28px;font-weight:700;line-height:1.15;letter-spacing:-.01em}
.hub .two{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.hub .tg{width:36px;height:20px;border-radius:999px;background:#C9D3DC;position:relative;display:inline-block;flex:none}
.hub .tg b{position:absolute;top:2px;left:2px;width:16px;height:16px;border-radius:50%;background:#fff}
.hub .tg.on{background:#1F9D6B}.hub .tg.on b{left:18px}
.hub .pb{width:20px;height:20px;border-radius:50%;background:#C9D3DC;display:inline-block;flex:none}
.hub .pb.on{background:#1F9D6B;box-shadow:0 0 0 4px #CFEBDD}
.hub .st{font-size:12px;font-weight:600;color:#66778A}
.hub .st.on{color:#137A52}
/* overview */
.hub .ov{display:grid;grid-template-columns:minmax(0,1.45fr) minmax(0,1fr);gap:12px}
.hub .hero{background:#0E2A47;border-radius:26px;padding:22px;color:#fff;box-shadow:0 8px 24px rgba(14,42,71,.18)}
.hub .hero i{color:#9FB3C8}
.hub .hero .muted{color:#9FB3C8}
.hub .hero .nm{color:#DCE6F0}
.hub .hero .num{font-size:76px;font-weight:700;line-height:1;letter-spacing:-.03em}
.hub .hero .unit{font-size:26px;font-weight:500;color:#9FB3C8;margin-left:4px}
.hub .hero .gn{background:rgba(61,220,160,.16);color:#6FE3B4}
.hub .hero .rd{background:rgba(255,107,107,.18);color:#FF9D9D}
.hub .hero .yl{background:rgba(255,196,76,.18);color:#FFD27A}
.hub .hero .bl{background:rgba(90,162,240,.2);color:#9CC7F7}
.hub .hero .gr{background:rgba(255,255,255,.1);color:#C5D3E2}
.hub .stats{display:flex;gap:22px}
.hub .stats div{display:flex;flex-direction:column;gap:2px}
.hub .stats b{font-size:20px;font-weight:600}
.hub .zones{display:grid;grid-template-columns:10fr 10fr 10fr 10fr;gap:3px;margin-top:8px}
.hub .zones span{height:6px;border-radius:3px}
.hub .zlab{display:grid;grid-template-columns:10fr 10fr 10fr 10fr;font-size:11px;color:#9FB3C8;margin-top:4px}
.hub .zwrap{position:relative}
.hub .zmark{position:absolute;top:-5px;width:4px;height:16px;border-radius:2px;background:#fff;box-shadow:0 0 0 3px #0E2A47;transform:translateX(-2px)}
.hub .bar{height:8px;border-radius:4px;background:#E3E8ED;overflow:hidden;margin-top:8px}
.hub .bar span{display:block;height:100%;border-radius:4px}
.hub .relays{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:10px}
.hub .relays div{background:#fff;border-radius:12px;padding:8px 0;text-align:center;font-size:12px;line-height:1.5;font-weight:500}
.hub .kpis{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:12px}
.hub table{width:100%;border-collapse:collapse;font-size:13px}
.hub th{color:#66778A;font-weight:500;text-align:left;padding:8px 10px;font-size:12px}
.hub td{padding:9px 10px;border-top:1px solid #E9EDF1}
.hub .scroll{max-height:330px;overflow:auto}
@media (max-width:900px){.hub .ov{grid-template-columns:1fr}.hub .kpis{grid-template-columns:1fr 1fr}}
@media (max-width:760px){.hub .grid2{grid-template-columns:1fr}.hub .arrow{display:none}.hub .hero .num{font-size:56px}}
label,[data-testid="stWidgetLabel"] p{color:#55667A!important}
.stApp,.stApp p,.stApp span,.stApp li{font-family:"DM Sans",Inter,"Segoe UI",sans-serif}
[data-testid="stCaptionContainer"],[data-testid="stCheckbox"] p{color:#55667A!important}
.stTextInput input,.stNumberInput input{background:#F5F7F9!important;color:#12202E!important}
[data-baseweb="select"]>div,[data-baseweb="input"],[data-baseweb="base-input"]{background:#fff!important;color:#12202E!important;border-color:#E3E8ED!important}
[data-baseweb="select"] div,[data-baseweb="select"] input{background-color:#fff!important;color:#12202E!important}
[data-baseweb="select"] svg{fill:#55667A!important}
[data-baseweb="popover"] ul,[data-baseweb="menu"]{background:#fff!important}
[data-baseweb="popover"] li{color:#12202E!important}
[data-testid="stNumberInput"] button{background:#F5F7F9!important;color:#12202E!important}
[data-testid="stForm"]{background:#fff;border:0;border-radius:22px;box-shadow:0 1px 2px rgba(18,32,46,.05)}
[data-testid="stFormSubmitButton"] button{background:#12202E;color:#fff;border:0;border-radius:999px;padding:.45rem 1.5rem;font-weight:600}
[data-testid="stFormSubmitButton"] button:hover{background:#1D6FB8;color:#fff}
.stPlotlyChart,.stPlotlyChart>div{border-radius:22px;overflow:hidden}
</style>
"""


def svg_img(markup, width, height, style=""):
    """The page sanitiser strips inline <svg>, so SVG drawings are embedded as images."""
    b64 = base64.b64encode(markup.encode()).decode()
    return (f'<img src="data:image/svg+xml;base64,{b64}" width="{width}" height="{height}" '
            f'style="display:block;{style}" alt="">')


def icon(name):
    return f'<i class="ti {name}"></i>'


LOGO = svg_img('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" width="26" height="26">'
               f'<path d="M11 3v11H5z" fill="{NAVY}"/><path d="M13 6l6 8h-6z" fill="{ORANGE}"/>'
               f'<path d="M3 16h18l-3 4.5H6z" fill="{NAVY}"/></svg>', 26, 26)


def pill(text, kind="gr", ic=None):
    return f'<span class="pill {kind}">{icon(ic) if ic else ""}{text}</span>'


def fmt(x, digits=1, suffix=""):
    """Number to text; None becomes a dash."""
    if x is None or (isinstance(x, float) and math.isnan(x)):
        return "-"
    return f"{x:.{digits}f}{suffix}"


def percentile95(values):
    if not values:
        return None
    s = sorted(values)
    return s[min(len(s) - 1, math.ceil(0.95 * len(s)) - 1)]


def polyline(values, width, height, lo, hi, pad=6):
    """Points string for an SVG line chart."""
    if len(values) < 2:
        return ""
    span = (hi - lo) or 1
    step = width / (len(values) - 1)
    pts = []
    for i, v in enumerate(values):
        y = height - pad - (min(max(v, lo), hi) - lo) / span * (height - 2 * pad)
        pts.append(f"{i * step:.1f},{y:.1f}")
    return " ".join(pts)


def html_table(headers, rows):
    head = "".join(f"<th>{h}</th>" for h in headers)
    body = "".join("<tr>" + "".join(f"<td>{c}</td>" for c in r) + "</tr>" for r in rows)
    return f"<table><tr>{head}</tr>{body}</table>"


def result_pill(res):
    return {"OK": pill("OK", "gn"), "NORISE": pill("NO LOAD", "yl"), "ABORT": pill("ABORT", "gr")}.get(
        res, pill(str(res), "gr"))


def last_on_event(evts, ch):
    """The most recent ON event of a channel, or None."""
    for e in reversed(evts):
        if e["ch"] == ch and e["state"] == 1:
            return e
    return None


# ---- temperature helpers --------------------------------------------------
TEMP_ZONES = [                                # (upper limit in °C, label, pill class, colour on navy)
    (25, "Cool", "bl", "#5AA2F0"),
    (35, "Normal", "gn", "#3CCB8E"),
    (45, "Warm", "yl", "#F2B33D"),
    (999, "Hot", "rd", "#F06A5A"),
]
TEMP_SCALE = (15.0, 55.0)                     # range of the zone bar


def temp_zone(t):
    for upper, label, kind, col in TEMP_ZONES:
        if t < upper:
            return label, kind, col
    return TEMP_ZONES[-1][1:]


def moving(values, k, how="mean"):
    """Trailing moving mean / min / max."""
    out = []
    for i in range(len(values)):
        w = values[max(0, i - k + 1): i + 1]
        out.append(sum(w) / len(w) if how == "mean" else (min(w) if how == "min" else max(w)))
    return out


def nice_axis(lo, hi, min_span, max_ticks=5):
    """Padded axis range and round tick values."""
    mid, half = (lo + hi) / 2, max((hi - lo) / 2 * 1.35, min_span / 2)
    lo, hi = mid - half, mid + half
    for step in (0.1, 0.2, 0.25, 0.5, 1, 2, 5, 10, 20):
        if (hi - lo) / step <= max_ticks:
            break
    t = math.ceil(lo / step) * step
    ticks = []
    while t <= hi + 1e-9:
        ticks.append(round(t, 6))
        t += step
    return lo, hi, ticks


def span_label(rows):
    try:
        a = datetime.strptime(rows[0]["time"][:19], "%Y-%m-%d %H:%M:%S")
        b = datetime.strptime(rows[-1]["time"][:19], "%Y-%m-%d %H:%M:%S")
        s = int((b - a).total_seconds())
        return f"last {s // 60} min {s % 60:02d} s" if s >= 60 else f"last {s} s"
    except Exception:
        return "recent"


def svg_trend(vals, times, lo, hi, ticks, line, grid, txt, w=660, h=200, fill=None, band=None,
              hline=None, dot_ring="#fff", tick_fmt="{:.1f}", stroke=2.4):
    """Line chart as an SVG image: gridlines, y-axis labels, optional band / area / dashed limit line."""
    L, R, T, B = 46, 14, 14, 26
    n = len(vals)
    if n < 2:
        return ""
    X = lambda i: L + i / (n - 1) * (w - L - R)
    Y = lambda v: T + (hi - min(max(v, lo), hi)) / ((hi - lo) or 1) * (h - T - B)
    g = ""
    for tv in ticks:
        y = Y(tv)
        g += (f'<line x1="{L}" y1="{y:.1f}" x2="{w - R}" y2="{y:.1f}" stroke="{grid}" stroke-width="1"/>'
              f'<text x="{L - 8}" y="{y + 4:.1f}" font-size="12" text-anchor="end" fill="{txt}">{tick_fmt.format(tv)}</text>')
    pts = " ".join(f"{X(i):.1f},{Y(v):.1f}" for i, v in enumerate(vals))
    extra = ""
    if band:
        top = [f"{X(i):.1f},{Y(b[1]):.1f}" for i, b in enumerate(band)]
        bot = [f"{X(i):.1f},{Y(b[0]):.1f}" for i, b in reversed(list(enumerate(band)))]
        extra += f'<polygon points="{" ".join(top + bot)}" fill="{line}" opacity=".18"/>'
    if fill:
        extra += f'<polygon points="{X(0):.1f},{Y(lo):.1f} {pts} {X(n - 1):.1f},{Y(lo):.1f}" fill="{line}" opacity=".12"/>'
    if hline:
        hv, hl, hc = hline
        extra += (f'<line x1="{L}" y1="{Y(hv):.1f}" x2="{w - R}" y2="{Y(hv):.1f}" stroke="{hc}" stroke-width="1.5" stroke-dasharray="6 4"/>'
                  f'<text x="{L + 8}" y="{Y(hv) - 6:.1f}" font-size="12" text-anchor="start" fill="{hc}" font-weight="600">{hl}</text>')
    xl = ""
    if times:
        for idx, anc in ((0, "start"), (n // 2, "middle"), (n - 1, "end")):
            xl += f'<text x="{X(idx):.1f}" y="{h - 6}" font-size="12" text-anchor="{anc}" fill="{txt}">{times[idx]}</text>'
    dot = f'<circle cx="{X(n - 1):.1f}" cy="{Y(vals[-1]):.1f}" r="5" fill="{line}" stroke="{dot_ring}" stroke-width="3"/>'
    markup = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" font-family="Segoe UI, Helvetica, Arial, sans-serif">{g}{extra}'
              f'<polyline points="{pts}" fill="none" stroke="{line}" stroke-width="{stroke}" stroke-linejoin="round" stroke-linecap="round"/>'
              f'{dot}{xl}</svg>')
    return svg_img(markup, w, h, "width:100%;height:auto")


# ==========================================================================
# 6. Overview, Signals and Processing (updates twice a second)
# ==========================================================================
def temperature_card(tel):
    """Navy hero card: big readout, trend chart with min-max band, zone bar."""
    temps = [(t["time"][11:19], t["temp_c"]) for t in tel[-600:] if t.get("temp_c") is not None]
    latest = tel[-1].get("temp_c")
    head = (f'<div style="display:flex;justify-content:space-between;align-items:center">'
            f'<span class="nm">{icon("ti-temperature")}Temperature</span><span class="muted">{span_label(tel[-600:])}</span></div>')
    if latest is None or len(temps) < 3:
        return (f'<div class="hero">{head}<div style="margin:18px 0 6px"><span class="num">--</span><span class="unit">°C</span></div>'
                f'{pill("Sensor fault", "rd", "ti-alert-triangle")}'
                f'<div class="muted" style="margin-top:10px">No valid reading from the temperature sensor. Check its wiring and pull-up.</div></div>')
    times, vals = [t[0] for t in temps], [t[1] for t in temps]
    k = 10
    avg, mn, mx = moving(vals, k), moving(vals, k, "min"), moving(vals, k, "max")
    zone, kind, zcol = temp_zone(latest)
    delta = sum(avg[-k:]) / len(avg[-k:]) - sum(avg[:k]) / len(avg[:k])
    if abs(delta) < 0.1:
        trend = pill("Steady", "gr", "ti-minus")
    else:
        trend = pill(f'{delta:+.1f} °C over the window', "gr", "ti-trending-up" if delta > 0 else "ti-trending-down")
    lo, hi, ticks = nice_axis(min(vals), max(vals), 1.0)
    chart = svg_trend(avg, times, lo, hi, ticks, ORANGE_ON_NAVY, "rgba(255,255,255,.14)", "#9FB3C8",
                      band=list(zip(mn, mx)), dot_ring=NAVY)
    a, b = TEMP_SCALE
    pos = max(0.0, min(1.0, (latest - a) / (b - a))) * 100
    seg = "".join(f'<span style="background:{z[3]}"></span>' for z in TEMP_ZONES)
    return f"""
    <div class="hero">{head}
      <div style="display:flex;justify-content:space-between;align-items:flex-end;flex-wrap:wrap;gap:14px;margin:14px 0 10px">
        <div><div><span class="num">{latest:.1f}</span><span class="unit">°C</span></div>
          <div style="display:flex;gap:6px;margin-top:10px">{pill(zone, kind, "ti-circle-check")}{trend}</div></div>
        <div class="stats"><div><span class="muted">Min</span><b>{min(vals):.1f}</b></div>
          <div><span class="muted">Average</span><b>{sum(vals) / len(vals):.1f}</b></div>
          <div><span class="muted">Max</span><b>{max(vals):.1f}</b></div></div>
      </div>
      {chart}
      <div class="muted" style="margin:2px 0 14px">Line: 10-sample moving average. Band: min to max in the same 10 samples.</div>
      <div class="zwrap"><div class="zones">{seg}</div><div class="zmark" style="left:{pos:.1f}%"></div></div>
      <div class="zlab"><span>Cool, below 25</span><span>Normal, 25 to 35</span><span>Warm, 35 to 45</span><span>Hot, above 45</span></div>
    </div>"""


def current_card(tel):
    last = tel[-1]
    window = tel[-240:]
    cur = [t["cur_a"] for t in window]
    times = [t["time"][11:19] for t in window]
    ymax = max(0.8, max(cur) * 1.15)
    lo, hi, ticks = nice_axis(0, ymax, 0.8, 4)
    lo = 0.0
    ticks = [t for t in ticks if t >= 0]
    high = last["cur_a"] > WARN_CURRENT_A
    status = pill("High current", "rd", "ti-alert-triangle") if high else pill("Normal", "gn", "ti-circle-check")
    chart = svg_trend(cur, times, lo, hi, ticks, BLUE, "#E3E8ED", MUTED, w=440, h=230, fill=True,
                      hline=(WARN_CURRENT_A, f"warning {WARN_CURRENT_A} A", WARN), tick_fmt="{:.1f} A")
    return f"""
    <div class="card">
      <div style="display:flex;justify-content:space-between;align-items:center"><span class="nm">{icon("ti-activity")}Total current</span>{status}</div>
      <div style="margin:12px 0 6px"><span class="big" style="font-size:44px">{last["cur_a"] * 1000:.0f}</span>
        <span style="font-size:18px;color:{MUTED};margin-left:3px">mA</span></div>
      {chart}
      <div class="two" style="margin-top:10px">
        <div class="tile"><div class="muted">Peak in window</div><b style="font-size:18px">{max(cur) * 1000:.0f} mA</b></div>
        <div class="tile"><div class="muted">Average in window</div><b style="font-size:18px">{sum(cur) / len(cur) * 1000:.0f} mA</b></div>
      </div>
    </div>"""


def inputs_card(last):
    sw = last["sw"]
    rows = ""
    for i in range(4):
        if i < 3:
            ctl = f'<span class="st {"on" if sw[i] else ""}">{"On" if sw[i] else "Off"}</span><span class="tg {"on" if sw[i] else ""}"><b></b></span>'
            ic = "ti-toggle-right" if sw[i] else "ti-toggle-left"
        else:                                              # the horn is a push button
            ctl = f'<span class="st {"on" if sw[i] else ""}">{"Pressed" if sw[i] else "Released"}</span><span class="pb {"on" if sw[i] else ""}"></span>'
            ic = "ti-circle-dot"
        rows += f'<div class="row"><span class="nm">{icon(ic)}{SWITCH_LABELS[i]}</span><span style="display:flex;align-items:center;gap:10px">{ctl}</span></div>'

    ldr, night = last["ldr"], last.get("night", 0)
    arc = max(0.0, min(1.0, ldr / 4095)) * 150.8
    col = "#4F6BD8" if night else "#E0A100"
    ring_svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="64" height="64" viewBox="0 0 64 64"><circle cx="32" cy="32" r="24" fill="none" '
                f'stroke="#E3E8ED" stroke-width="6"/><circle cx="32" cy="32" r="24" fill="none" '
                f'stroke="{col}" stroke-width="6" stroke-linecap="round" stroke-dasharray="{arc:.1f} 150.8" '
                f'transform="rotate(-90 32 32)"/></svg>')
    ring = (f'<div style="position:relative;width:70px;height:70px;margin:6px auto 4px">{svg_img(ring_svg, 70, 70)}'
            f'<i class="ti {"ti-moon" if night else "ti-sun"}" style="position:absolute;left:0;right:0;top:23px;'
            f'text-align:center;font-size:24px;color:{col}"></i></div>')

    pct = max(0.0, min(100.0, float(last.get("fuel_pct", 0))))
    theta = math.radians(180 - pct * 1.8)
    nx, ny = 32 + 18 * math.cos(theta), 44 - 18 * math.sin(theta)
    fcol = OK if pct >= 30 else (WARN if pct >= 15 else BAD)
    gauge = svg_img(
        f'<svg xmlns="http://www.w3.org/2000/svg" width="64" height="54" viewBox="0 0 64 54"><path d="M8 44 A24 24 0 0 1 56 44" fill="none" '
        f'stroke="#E3E8ED" stroke-width="6" stroke-linecap="round"/>'
        f'<path d="M8 44 A24 24 0 0 1 56 44" fill="none" stroke="{fcol}" stroke-width="6" stroke-linecap="round" '
        f'stroke-dasharray="{pct * 0.754:.1f} 80"/><line x1="32" y1="44" x2="{nx:.1f}" y2="{ny:.1f}" '
        f'stroke="{INK}" stroke-width="2" stroke-linecap="round"/><circle cx="32" cy="44" r="3" fill="{INK}"/>'
        f'<text x="3" y="54" font-size="9" fill="{MUTED}">E</text><text x="55" y="54" font-size="9" fill="{MUTED}">F</text></svg>',
        96, 66, "margin:0 auto")

    return f"""
    <div class="card col">
      <div class="head"><b>Signal inputs</b><div class="muted">3 switches, 1 push button, 2 sensors</div></div>
      {rows}
      <div class="two" style="margin-top:4px">
        <div class="tile" style="text-align:center"><div class="muted" style="text-align:left">Ambient light</div>{ring}
          {pill("Night", "bl", "ti-moon") if night else pill("Day", "yl", "ti-sun")}<div class="muted" style="margin-top:4px">raw {ldr} / 4095</div></div>
        <div class="tile" style="text-align:center"><div class="muted" style="text-align:left">Fuel level</div>
          <div style="margin-top:6px">{gauge}</div>
          <div class="nm" style="justify-content:center">{icon("ti-gas-station")}{pct:.0f} %</div>
          <div class="muted" style="margin-top:2px">{pill("Low fuel", "rd", "ti-alert-triangle") if pct < 15 else "raw " + str(last.get("fuel_raw", "-"))}</div></div>
      </div>
    </div>"""


def outputs_card(last, evts):
    rows = ""
    known = verified = 0
    problems = []
    for ch in range(1, 5):
        name, ic = CHANNELS[ch]
        on = last["rly"][ch - 1]
        ev = last_on_event(evts, ch)
        if ev:
            known += 1
            if ev["res"] == "OK":
                verified += 1
            else:
                problems.append(f"{name}: no current rise")
        if not on:
            badge, ma = pill("OFF", "gr"), "0 mA"
        elif ev is None:
            badge, ma = pill("ON", "gn"), "-"
        else:
            badge = result_pill(ev["res"])
            ma = fmt((ev.get("steady_a") or 0) * 1000, 0, " mA")
        rows += (f'<div class="row"><span class="nm">{icon(ic)}{name}</span>'
                 f'<span style="display:flex;align-items:center;gap:10px"><span class="muted">{ma}</span>{badge}</span></div>')
    sub = "All loads responding" if not problems and known else ("; ".join(problems) if problems else "No events yet")
    pctv = (verified / known * 100) if known else 0
    barcol = OK if known and verified == known else (WARN if known else "#C9D3DC")
    return f"""
    <div class="card col">
      <div class="head"><b>Signal outputs</b><div class="muted">4 loads, each verified by its current rise</div></div>
      {rows}
      <div class="tile" style="flex:1;margin-top:4px;display:flex;flex-direction:column;justify-content:center">
        <div class="nm">{icon("ti-shield-check")}Loads verified</div>
        <div class="big" style="margin-top:6px">{verified} / {known}</div>
        <div class="bar"><span style="width:{pctv:.0f}%;background:{barcol}"></span></div>
        <div class="muted" style="margin-top:8px">{sub}</div>
      </div>
    </div>"""


def processing_card(tel, evts):
    last = tel[-1]
    bus = [t["bus_v"] for t in tel[-60:]]
    spark = polyline(bus, 100, 28, min(bus) - 0.02, max(bus) + 0.02, 3)
    lats = [e["lat_ms"] for e in evts if e.get("src") == "SW" and e.get("lat_ms") is not None]
    p95 = percentile95(lats)
    lat_ok = p95 is None or p95 <= LIMIT_LATENCY_P95_MS
    lat_pct = min(100.0, (p95 or 0) / LIMIT_LATENCY_P95_MS * 100)
    cells = "".join(
        f'<div><span style="color:{OK if last["rly"][i] else "#C9D3DC"};font-size:16px">●</span><br>K{i + 1} {"on" if last["rly"][i] else "off"}</div>'
        for i in range(4))
    mode = last.get("mode", "MAN")
    spark_svg = svg_img(
        f'<svg xmlns="http://www.w3.org/2000/svg" width="100" height="28" viewBox="0 0 100 28" preserveAspectRatio="none">'
        f'<polyline points="{spark}" fill="none" stroke="{BLUE}" stroke-width="2" vector-effect="non-scaling-stroke"/></svg>',
        "100%", 28)

    log = ""
    for e in reversed(evts[-10:]):
        log += ("<tr>" + f'<td>{e["time"][11:19]}</td><td>{CHANNELS.get(e["ch"], ("?",))[0]}</td>'
                f'<td>{on_off(e["state"])}</td><td>{e.get("src") or "-"}</td>'
                f'<td>{fmt(e.get("lat_ms"), 1, " ms")}</td><td>{result_pill(e.get("res"))}</td></tr>')
    if not log:
        log = '<tr><td colspan="6" class="muted">No events yet</td></tr>'

    return f"""
    <div class="kpis">
      <div class="card"><div class="nm">{icon("ti-bolt")}Bus voltage</div><div class="big" style="margin-top:8px">{last["bus_v"]:.2f} V</div>
        <div style="margin-top:8px">{spark_svg}</div></div>
      <div class="card"><div class="nm">{icon("ti-stopwatch")}Switch to load latency</div>
        <div class="big" style="margin-top:8px;color:{INK if lat_ok else BAD}">{fmt(lats[-1] if lats else None, 1, " ms")}</div>
        <div class="bar"><span style="width:{lat_pct:.0f}%;background:{OK if lat_ok else BAD}"></span></div>
        <div class="muted" style="margin-top:6px">p95 {fmt(p95, 0)} of {LIMIT_LATENCY_P95_MS} ms limit</div></div>
      <div class="card"><div class="nm">{icon("ti-toggle-right")}Relays</div><div class="relays" style="margin-top:12px">{cells}</div></div>
      <div class="card"><div class="nm">{icon("ti-settings")}Mode</div>
        <div style="margin-top:10px">{pill("AUTO", "yl", "ti-sun") if mode == "AUTO" else pill("MANUAL", "gr", "ti-hand-click")}</div>
        <div class="muted" style="margin-top:8px">{"Anchor light on by the light sensor" if mode == "AUTO" else "Operator switches"}</div></div>
    </div>
    <div class="card" style="margin-top:12px"><div class="nm" style="margin-bottom:6px">{icon("ti-list")}Event log, newest first</div>
      <table><tr><th>Time</th><th>Channel</th><th>State</th><th>Source</th><th>Latency</th><th>Result</th></tr>{log}</table></div>"""


@st.fragment(run_every=0.5)
def live_view():
    snap = get_store().snapshot()
    tel, evts = snap["tel"], snap["evt"]
    live = snap["last_rx"] > 0 and time.time() - snap["last_rx"] < 2
    link = pill("LIVE", "gn", "ti-plug-connected") if live else pill("NO DATA", "rd", "ti-plug-off")
    status = (f'{link}{pill("Bad lines " + str(snap["bad_lines"]), "gr", "ti-alert-circle")}'
              f'{pill("Dropped " + str(snap["tel_gaps"] + snap["evt_gaps"]), "gr", "ti-package-off")}'
              f'{pill("Run " + snap["run_id"], "gr", "ti-clock")}')
    if not tel:
        st.html(f'<div class="hub"><div class="sec" id="overview"><h2>Overview</h2><div style="display:flex;gap:6px">{status}</div></div>'
                f'<div class="card muted">Waiting for the first telemetry line from the {"simulator" if SIM else "ESP32 on " + str(PORT)}...<br>'
                f'Port: {htmllib.escape(snap["status"])} · bytes received: {snap["bytes_rx"]} · last raw line: {htmllib.escape(snap["last_raw"] or "(none)")}'
                f'{"<br>Port error: " + htmllib.escape(snap["error"]) if snap["error"] else ""}</div></div>')
        return
    last = tel[-1]
    st.html(f"""
    <div class="hub">
      <div class="sec" id="overview"><h2>Overview</h2><div style="display:flex;gap:6px;flex-wrap:wrap">{status}</div></div>
      <div class="ov">{temperature_card(tel)}{current_card(tel)}</div>
      <div class="sec" id="signals"><h2>Signals</h2><span class="muted">Operator inputs on the left, loads on the right</span></div>
      <div class="grid2">
        {inputs_card(last)}
        <div class="col" style="padding-top:62px">
          {"".join('<div class="arrow"><i class="ti ti-arrow-right"></i></div>' for _ in range(4))}</div>
        {outputs_card(last, evts)}
      </div>
      <div class="sec" id="processing"><h2>Processing</h2><span class="muted">INA219 current monitor and relay module</span></div>
      {processing_card(tel, evts)}
    </div>""")



# ==========================================================================
# 7. Analysis (reads the CSV files, updates every 10 seconds)
# ==========================================================================
def load_csv(name):
    path = DATA_DIR / name
    if not path.exists() or path.stat().st_size == 0:
        return pd.DataFrame()
    return pd.read_csv(path, encoding="utf-8-sig")


def count_gaps(df, col):
    """Missing numbers in a counter column, counted separately inside each run."""
    if df.empty or col not in df:
        return 0
    total = 0
    for _, g in df.groupby("run_id"):
        total += int((g[col].diff().dropna() - 1).clip(lower=0).sum())
    return total


def verdict(value, limit):
    if value is None or pd.isna(value):
        return pill("NO DATA", "gr")
    return pill("PASS", "gn") if value <= limit else pill("FAIL", "rd")


def style_fig(fig, title, height=300, legend=False):
    fig.update_layout(title=dict(text=title, x=0.01, font=dict(color=INK, size=16, family="DM Sans, sans-serif")),
                      paper_bgcolor=SURFACE, plot_bgcolor=SURFACE, font=dict(color=MUTED, family="DM Sans, sans-serif", size=12),
                      margin=dict(l=52, r=22, t=56, b=56), height=height, showlegend=legend, hovermode="closest",
                      legend=dict(orientation="h", y=1.12, x=1, xanchor="right", font=dict(color=INK)),
                      hoverlabel=dict(bgcolor=INK, font=dict(color="#fff", family="DM Sans, sans-serif")))
    fig.update_xaxes(gridcolor="#EEF1F4", zeroline=False, linecolor=LINE, tickfont=dict(color=MUTED), title_font=dict(color=MUTED))
    fig.update_yaxes(gridcolor="#EEF1F4", zeroline=False, tickfont=dict(color=MUTED), title_font=dict(color=MUTED))
    return fig


def show(fig):
    st.plotly_chart(fig, theme=None, config={"displayModeBar": False})


def empty_card(text):
    st.html(f'<div class="hub"><div class="card muted" style="height:300px;display:flex;align-items:center;'
            f'justify-content:center;text-align:center">{text}</div></div>')


@st.fragment(run_every=10)
def analysis_view():
    evt, tel, cal = load_csv("events.csv"), load_csv("telemetry.csv"), load_csv("calibration.csv")
    st.html('<div class="hub"><div class="sec" id="analysis"><h2>Analysis</h2>'
            '<span class="muted">Evidence for the test record. Data is read from the CSV files.</span></div></div>')
    if evt.empty and tel.empty:
        st.html(f'<div class="hub"><div class="card muted">No logged data yet in {htmllib.escape(str(DATA_DIR))}</div></div>')
        return

    runs = sorted(set(evt.get("run_id", [])) | set(tel.get("run_id", [])), reverse=True)
    pick = st.selectbox("Run", ["All runs"] + [str(r) for r in runs])
    if pick != "All runs":
        evt = evt[evt["run_id"].astype(str) == pick] if not evt.empty else evt
        tel = tel[tel["run_id"].astype(str) == pick] if not tel.empty else tel
        cal = cal[cal["run_id"].astype(str) == pick] if not cal.empty else cal

    settled = st.checkbox("Settled baseline only (exclude events fired while the load current was still decaying, base > 2 mA)", value=True)
    if settled and not evt.empty:
        evt_valid = evt[~((evt["state"] == "ON") & (evt["base_a"].abs() > 0.002))]
    else:
        evt_valid = evt
    n_excl = len(evt) - len(evt_valid)
    if n_excl:
        st.caption(f"{n_excl} rapid-actuation events excluded from latency and current statistics.")
    peak_evt = evt["inrush_a"].max() if not evt.empty else None
    evt = evt_valid
    sw_evt = evt[evt["source"] == "SW"] if not evt.empty else pd.DataFrame()
    lat = sw_evt["latency_ms"].dropna() if not sw_evt.empty else pd.Series(dtype=float)
    p95 = lat.quantile(0.95) if len(lat) else None
    cal_err = cal[["err_pct_v", "err_pct_i"]].abs().max().max() if not cal.empty else None
    peaks = [v for v in (tel["cur_a"].max() if not tel.empty else None, peak_evt) if v is not None and v == v]
    peak = max(peaks) if peaks else None
    gaps = count_gaps(tel, "n") + count_gaps(evt, "seq")

    checks = [
        ("Switch-to-load latency, p95", fmt(p95, 1, " ms"), f"{LIMIT_LATENCY_P95_MS} ms", verdict(p95, LIMIT_LATENCY_P95_MS)),
        ("INA219 error, worst", fmt(cal_err, 2, " %"), f"{LIMIT_CAL_ERR_PCT} %", verdict(cal_err, LIMIT_CAL_ERR_PCT)),
        ("Peak total current", fmt(peak, 3, " A"), f"{LIMIT_PEAK_A} A", verdict(peak, LIMIT_PEAK_A)),
        ("Dropped lines", str(gaps), "0", pill("PASS", "gn") if gaps == 0 else pill("FAIL", "rd")),
    ]
    all_pass = all("PASS" in c[3] for c in checks)
    overall = pill("All pass", "gn", "ti-circle-check") if all_pass else pill("Check results", "yl", "ti-alert-triangle")
    st.html(f'<div class="hub"><div class="card"><div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:6px">'
            f'<div class="nm">{icon("ti-circle-check")}Acceptance criteria</div>{overall}</div>'
            f'{html_table(["Criterion", "Measured", "Limit", "Result"], checks)}</div></div>')

    a, b = st.columns(2)
    with a:
        if len(lat):
            fig = px.histogram(lat, nbins=25, color_discrete_sequence=[BLUE])
            fig.add_vline(x=LIMIT_LATENCY_P95_MS, line_dash="dash", line_color=BAD, annotation_text="limit")
            fig.update_layout(xaxis_title="Latency (ms)", yaxis_title="Count")
            show(style_fig(fig, "Switch-to-load latency"))
        else:
            empty_card("Latency histogram appears after the first switch events")
    with b:
        bounce = sw_evt.dropna(subset=["bounces"]) if not sw_evt.empty else pd.DataFrame()
        if len(bounce):
            fig = px.box(bounce, x="channel", y="bounces", color_discrete_sequence=[BLUE])
            fig.update_layout(xaxis_title="", yaxis_title="Bounces per press")
            show(style_fig(fig, "Switch contact bounce"))
        else:
            empty_card("Bounce chart appears after the first switch events")

    c, d = st.columns(2)
    with c:
        on = evt[(evt["state"] == "ON")].dropna(subset=["steady_a"]) if not evt.empty else pd.DataFrame()
        if len(on):
            means = on.groupby("channel")[["inrush_a", "steady_a"]].mean().reset_index().melt("channel")
            fig = px.bar(means, x="channel", y="value", color="variable", barmode="group",
                         color_discrete_map={"inrush_a": ORANGE, "steady_a": BLUE})
            fig.update_layout(xaxis_title="", yaxis_title="Amps", legend_title="")
            fig.update_traces(marker_cornerradius=4)
            show(style_fig(fig, "Start-up peak vs steady current", legend=True))
        else:
            empty_card("Current chart appears after the first load switches on")
    with d:
        if not cal.empty and cal["meter_ma"].notna().any():
            pts = cal.dropna(subset=["meter_ma", "ina_ma"])
            top = float(max(pts["meter_ma"].max(), pts["ina_ma"].max())) * 1.1
            fig = go.Figure([go.Scatter(x=[0, top], y=[0, top], mode="lines", line=dict(color="#A9B6C3", dash="dash")),
                             go.Scatter(x=pts["meter_ma"], y=pts["ina_ma"], mode="markers", marker=dict(color=BLUE, size=10, line=dict(color="#fff", width=2)))])
            fig.update_layout(xaxis_title="Multimeter (mA)", yaxis_title="INA219 (mA)")
            show(style_fig(fig, "INA219 vs multimeter"))
        else:
            empty_card("Log a calibration point below to see INA219 vs multimeter")

    if not tel.empty:
        t = tel.iloc[::max(1, len(tel) // 3000)].copy()
        t["x"] = pd.to_datetime(t["time"])
        temp = t.dropna(subset=["temp_c"])
        if len(temp) > 3:
            k = 10
            avg = temp["temp_c"].rolling(k, min_periods=1).mean()
            lo_b = temp["temp_c"].rolling(k, min_periods=1).min()
            hi_b = temp["temp_c"].rolling(k, min_periods=1).max()
            st.html(f'<div class="hub"><div class="card" style="margin:8px 0 0;display:flex;gap:34px;flex-wrap:wrap;align-items:flex-end">'
                    f'<div><div class="muted">Temperature, latest</div><div class="big">{temp["temp_c"].iloc[-1]:.1f} °C</div></div>'
                    f'<div><div class="muted">Min</div><b style="font-size:20px">{temp["temp_c"].min():.1f}</b></div>'
                    f'<div><div class="muted">Average</div><b style="font-size:20px">{temp["temp_c"].mean():.1f}</b></div>'
                    f'<div><div class="muted">Max</div><b style="font-size:20px">{temp["temp_c"].max():.1f}</b></div></div></div>')
            fig = go.Figure([
                go.Scatter(x=temp["x"], y=hi_b, mode="lines", line=dict(width=0), hoverinfo="skip", showlegend=False),
                go.Scatter(x=temp["x"], y=lo_b, mode="lines", line=dict(width=0), fill="tonexty",
                           fillcolor="rgba(219,100,24,.16)", name="Min to max band", hoverinfo="skip"),
                go.Scatter(x=temp["x"], y=avg, mode="lines", name="Moving average (10 samples)", line=dict(color=ORANGE, width=2),
                           hovertemplate="%{y:.2f} °C<extra></extra>"),
            ])
            c, half = (temp["temp_c"].min() + temp["temp_c"].max()) / 2, max((temp["temp_c"].max() - temp["temp_c"].min()) / 2 * 1.35, 0.5)
            fig.update_layout(yaxis_title="°C", hovermode="x unified")
            fig.update_yaxes(range=[c - half, c + half])
            show(style_fig(fig, "Temperature over the run", height=340, legend=True))
        else:
            empty_card("Temperature chart appears once the sensor reports valid readings")
        fig = go.Figure(go.Scatter(x=t["x"], y=t["cur_a"], mode="lines", line=dict(color=BLUE, width=2),
                                   fill="tozeroy", fillcolor="rgba(29,111,184,.10)", hovertemplate="%{y:.3f} A<extra></extra>"))
        fig.add_hline(y=WARN_CURRENT_A, line_dash="dash", line_color=WARN, annotation_text=f"warning {WARN_CURRENT_A} A")
        fig.update_layout(yaxis_title="Amps", hovermode="x unified")
        show(style_fig(fig, "Total current over the run", height=320))

    rows = []
    if not evt.empty:
        for _, r in evt.iloc[::-1].head(200).iterrows():
            rows.append([str(r["time"])[:19], r["channel"], r["state"], r["source"], fmt(r["latency_ms"], 1, " ms"),
                         fmt(r["steady_a"] * 1000 if pd.notna(r["steady_a"]) else None, 0, " mA"), result_pill(r["result"])])
    st.html(f'<div class="hub"><div class="card" style="margin-top:8px"><div class="nm" style="margin-bottom:6px">{icon("ti-list")}Full event log (latest 200)</div>'
            f'<div class="scroll">{html_table(["Time", "Channel", "State", "Source", "Latency", "Steady current", "Result"], rows)}</div></div></div>')

    if not cal.empty:
        crow = [[str(r["time"])[:19], htmllib.escape(str(r["point"])), fmt(r["meter_ma"], 1), fmt(r["ina_ma"], 1),
                 fmt(r["err_pct_i"], 2, " %"), fmt(r["meter_v"], 3), fmt(r["ina_v"], 3), fmt(r["err_pct_v"], 2, " %")]
                for _, r in cal.iterrows()]
        st.html(f'<div class="hub"><div class="card" style="margin-top:8px"><div class="nm" style="margin-bottom:6px">{icon("ti-adjustments")}Calibration points</div>'
                f'{html_table(["Time", "Point", "Meter mA", "INA219 mA", "Error", "Meter V", "INA219 V", "Error"], crow)}</div></div>')


def calibration_form():
    """The one place with a button: log a multimeter comparison point into calibration.csv."""
    st.html('<div class="hub"><div class="sec"><h2>Log a calibration point</h2>'
            '<span class="muted">Compare the INA219 with your multimeter. Leave a reading at 0 to skip it.</span></div></div>')
    with st.form("cal_form", clear_on_submit=True):
        c1, c2, c3 = st.columns(3)
        point = c1.selectbox("Point", ["No load", "Nav + Anchor + Horn", "Motor", "Other"])
        meter_v = c2.number_input("Multimeter volts (V)", min_value=0.0, step=0.01, format="%.3f")
        meter_ma = c3.number_input("Multimeter current (mA)", min_value=0.0, step=0.1, format="%.1f")
        notes = st.text_input("Notes (optional)")
        go_log = st.form_submit_button("Log calibration point")
    if go_log:
        store = get_store()
        snap = store.snapshot()
        if len(snap["tel"]) < 3:
            st.error("No live data yet. Start the simulator or connect the ESP32 first.")
            return
        recent = snap["tel"][-10:]
        ina_v = sum(t["bus_v"] for t in recent) / len(recent)
        ina_ma = sum(t["cur_a"] for t in recent) / len(recent) * 1000
        row = {"time": now_str(), "point": point, "meter_v": meter_v or None, "meter_ma": meter_ma or None,
               "ina_v": round(ina_v, 3), "ina_ma": round(ina_ma, 1), "notes": notes, "run_id": snap["run_id"],
               "err_pct_v": round((ina_v - meter_v) / meter_v * 100, 2) if meter_v else None,
               "err_pct_i": round((ina_ma - meter_ma) / meter_ma * 100, 2) if meter_ma else None}
        log_csv("calibration.csv", CAL_COLS, row)
        st.success(f"Logged: INA219 read {ina_v:.3f} V and {ina_ma:.1f} mA.")


# ==========================================================================
# 8. Page layout
# ==========================================================================
st.set_page_config(page_title="Cockpit Hub", layout="wide")
st.html(CSS)
st.html(f"""
<div class="hub"><div class="hub-nav">
  <div class="logo">{LOGO}Cockpit Hub</div>
  <div class="tabs"><a class="on" href="#overview">Overview</a><a href="#signals">Signals</a><a href="#processing">Processing</a><a href="#analysis">Analysis</a></div>
  <div>{pill("SIMULATOR: fake data", "yl", "ti-flask") if SIM else pill("ESP32 on " + str(PORT), "gn", "ti-plug-connected")}</div>
</div></div>""")

live_view()
analysis_view()
calibration_form()
