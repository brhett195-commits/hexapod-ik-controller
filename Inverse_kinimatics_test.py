import serial
import serial.tools.list_ports
import time
import math
import threading
import sys
from http.server import HTTPServer, BaseHTTPRequestHandler
import urllib.parse

def _probe_port(device):
    try:
        s = serial.Serial(device, 9600, timeout=0.15)
        s.reset_input_buffer()
        s.write(bytes([0x90, 0x00]))
        data = s.read(2)
        if len(data) == 2:
            return s
        s.close()
    except Exception:
        pass
    return None

def find_maestro():
    POLOLU_VID = 0x1FFB
    all_ports = serial.tools.list_ports.comports()
    print("Available serial ports:")
    for p in all_ports:
        vid = f"{p.vid:#06x}" if p.vid is not None else "N/A"
        pid = f"{p.pid:#06x}" if p.pid is not None else "N/A"
        print(f"  {p.device}  VID={vid}  PID={pid}  desc={p.description}")
    pololu = [p for p in all_ports if p.vid == POLOLU_VID]
    if pololu:
        pololu.sort(key=lambda p: (0 if p.device.startswith('/dev/cu.') else 1, p.pid or 0, p.device))
        for p in pololu:
            print(f"  Probing {p.device} …", end=" ", flush=True)
            s = _probe_port(p.device)
            if s:
                print("✓ Maestro responded")
                return p.device, s
            print("no response")
        for p in pololu:
            if p.device.startswith('/dev/cu.'):
                print(f"  Falling back to {p.device} (no probe response)")
                return p.device, None
        print(f"  Falling back to {pololu[0].device} (no probe response)")
        return pololu[0].device, None
    for p in all_ports:
        desc = (p.description or "").lower()
        mfr  = (p.manufacturer or "").lower()
        if any(k in desc or k in mfr for k in ("pololu", "maestro")):
            return p.device, None
    available = [p.device for p in all_ports]
    raise RuntimeError(
        "Pololu Maestro not found. Available ports: " +
        (", ".join(available) if available else "none") +
        "\nCheck:\n"
        "  1. USB cable is connected\n"
        "  2. Maestro Control Center → Serial: set to 'USB Dual Port'\n"
        "  3. All servo channels set to mode 'Servo' (not Input/Output)")

ACTIVE_LEGS = list(range(6))
ACTIVE_LEGS_SET  = set(ACTIVE_LEGS)
ACTIVE_CHANNELS  = set()
for _leg in ACTIVE_LEGS:
    for _j in range(3):
        ACTIVE_CHANNELS.add(_leg * 3 + _j)

COXA  = 50.8
FEMUR = 109.2
TIBIA = 190.5

DEFAULT_X = 0.0
DEFAULT_Y = -TIBIA
DEFAULT_Z = COXA + FEMUR

_S35  = math.sin(math.radians(35))
_C35  = math.cos(math.radians(35))
_C145 = math.cos(math.radians(145))

RIGHT_LEGS = {3, 4, 5}

gait_running  = False
gait_stance   = 0.0
gait_step_len = 60.0
gait_step_h   = 40.0
gait_body_h   = 35.0
gait_speed    = 1.0
gait_dir_x    = 0.0
gait_dir_z    = 1.0
gait_turn     = 0.0
gait_lock     = threading.Lock()
gait_thread   = None

print("Connecting to Pololu Mini Maestro...")
PORT, _probed_ser = find_maestro()
print(f"Found Maestro at {PORT}")
ser = _probed_ser if _probed_ser else serial.Serial(PORT, 9600, timeout=1)

current_pulses      = [1500] * 18
_last_sent_pulses   = [1500] * 18
_smooth_pulses      = [1500.0] * 18
_MAX_PULSE_STEP     = 120
_SMOOTH_ALPHA       = 0.5
coxa_trims = [-10.0, 3.0, -8.0, 3.0, 7.0, -9.0]

def angle_to_pulse(a):
    return int(1500 + (a / 135.0) * 1000)

def _set_target(channel, pulse_us):
    q  = int(pulse_us) * 4
    lo = q & 0x7F
    hi = (q >> 7) & 0x7F
    try:
        ser.write(bytes([0x84, channel & 0x1F, lo, hi]))
    except serial.SerialException as exc:
        print(f"[serial error] ch{channel}: {exc}", file=sys.stderr)

def _disable_channel(channel):
    try:
        ser.write(bytes([0x84, channel & 0x1F, 0, 0]))
    except serial.SerialException as exc:
        print(f"[serial error] disable ch{channel}: {exc}", file=sys.stderr)

def get_position_us(channel):
    try:
        ser.reset_input_buffer()
        ser.write(bytes([0x90, channel & 0x1F]))
        data = ser.read(2)
        if len(data) == 2:
            return (data[0] | (data[1] << 8)) // 4
    except serial.SerialException:
        pass
    return None

def send_legs():
    global _last_sent_pulses
    for i in ACTIVE_CHANNELS:
        _smooth_pulses[i] += _SMOOTH_ALPHA * (current_pulses[i] - _smooth_pulses[i])
        target = int(_smooth_pulses[i])
        delta  = target - _last_sent_pulses[i]
        if abs(delta) > _MAX_PULSE_STEP:
            target = _last_sent_pulses[i] + (_MAX_PULSE_STEP if delta > 0 else -_MAX_PULSE_STEP)
        _last_sent_pulses[i] = target
        _set_target(i, target)

def send_leg_only(leg):
    if leg not in ACTIVE_LEGS_SET:
        return
    global _last_sent_pulses
    b = leg * 3
    for i in range(3):
        ch     = b + i
        target = current_pulses[ch]
        delta  = target - _last_sent_pulses[ch]
        if abs(delta) > _MAX_PULSE_STEP:
            target = _last_sent_pulses[ch] + (_MAX_PULSE_STEP if delta > 0 else -_MAX_PULSE_STEP)
        _last_sent_pulses[ch] = target
        _set_target(ch, target)

def set_leg_pulses(leg, coxa, femur, tibia):
    b = leg * 3
    current_pulses[b]   = angle_to_pulse(coxa + coxa_trims[leg])
    current_pulses[b+1] = angle_to_pulse(femur)
    current_pulses[b+2] = angle_to_pulse(tibia)

def disable_all():
    for ch in ACTIVE_CHANNELS:
        _disable_channel(ch)

def solve_ik(fx, fy, fz):
    coxa_deg = math.degrees(math.atan2(fx, fz))
    horiz = math.sqrt(fx*fx + fz*fz)
    dx = horiz - COXA
    L = math.sqrt(dx*dx + fy*fy)
    if L > FEMUR + TIBIA or L < abs(FEMUR - TIBIA):
        return None
    a1 = math.atan2(fy, dx)
    ca2 = (FEMUR*FEMUR + L*L - TIBIA*TIBIA) / (2*FEMUR*L)
    a2 = math.acos(max(-1.0, min(1.0, ca2)))
    femur_deg = math.degrees(a1 + a2)
    ck = (FEMUR*FEMUR + TIBIA*TIBIA - L*L) / (2*FEMUR*TIBIA)
    tibia_deg = 90 - math.degrees(math.acos(max(-1.0, min(1.0, ck))))
    if max(abs(coxa_deg), abs(femur_deg), abs(tibia_deg)) > 135:
        return None
    return coxa_deg, femur_deg, tibia_deg

def move_leg(leg, x, y, z):
    if leg not in ACTIVE_LEGS_SET:
        return
    if leg in RIGHT_LEGS:
        x = -x
    r = solve_ik(DEFAULT_X + x, DEFAULT_Y + y, DEFAULT_Z + z)
    if r:
        set_leg_pulses(leg, *r)

def ease(t):
    return 0.5 - 0.5 * math.cos(t * math.pi)

def trajectory(phase, step_len, step_h, body_h):
    # Maximum Y offset to keep foot at least 40mm below coxa so IK always works
    MAX_Y = TIBIA - 40  # = 150.5
    if phase < 0.5:
        t = phase / 0.5
        x = -step_len/2 + step_len * ease(t)
        swing_y = body_h + step_h * math.sin(math.pi * t) ** 2
        y = min(swing_y, MAX_Y)
    else:
        t = (phase - 0.5) / 0.5
        x = step_len/2 - step_len * t
        y = min(body_h, MAX_Y)
    return x, y

RAMP_SECONDS = 0.6

def gait_loop():
    elapsed      = 0.0
    real_elapsed = 0.0
    prev_time    = time.time()
    stop_target  = None
    for i in ACTIVE_CHANNELS:
        _smooth_pulses[i] = float(_last_sent_pulses[i])

    while True:
        with gait_lock:
            running = gait_running
            speed  = gait_speed
            slen   = gait_step_len
            sh     = gait_step_h
            bh     = gait_body_h
            stance = gait_stance
            dx     = gait_dir_x
            dz     = gait_dir_z
            turn   = gait_turn

        now          = time.time()
        dt           = min(now - prev_time, 0.05)
        prev_time    = now
        elapsed     += dt * speed
        real_elapsed += dt
        phase_fb  = elapsed % 1.0

        if not running:
            if stop_target is None:
                stop_target = elapsed - phase_fb + 1.0
            if elapsed >= stop_target:
                break
        else:
            stop_target = None

        phase_m = (elapsed + 0.5) % 1.0
        ramp = min(real_elapsed / RAMP_SECONDS, 1.0)
        effective_slen = slen * ramp

        d_fb, y_fb = trajectory(phase_fb, effective_slen, sh, bh)
        d_m,  y_m  = trajectory(phase_m,  effective_slen, sh, bh)

        move_leg(0, d_fb*( dx*_C35 + dz*_S35) + d_fb*turn,  y_fb, stance + d_fb*(-dx*_S35 + dz*_C35))
        move_leg(2, d_fb*(-dx*_C35 + dz*_S35) + d_fb*turn,  y_fb, stance + d_fb*(-dx*_S35 + dz*_C145))
        move_leg(4, d_fb* dz        - d_fb*turn,              y_fb, stance + d_fb* dx)

        move_leg(1, d_m * dz         + d_m*turn,             y_m,  stance - d_m * dx)
        move_leg(3, d_m*(dz*_S35 - dx*_C35) - d_m*turn,     y_m,  stance + d_m*(dx*_S35 + dz*_C35))
        move_leg(5, d_m*(dz*_S35 + dx*_C35) - d_m*turn,     y_m,  stance + d_m*(dx*_S35 + dz*_C145))

        send_legs()
        time.sleep(0.02)

    with gait_lock:
        bh     = gait_body_h
        stance = gait_stance
    for i in range(6):
        move_leg(i, 0, bh, stance)
    send_legs()

print()
print("=" * 55)
print("  ⚡  SERVO POWER REMINDER  ⚡")
print("  USB-C only powers the Maestro's logic chip.")
print("  Servos need EXTERNAL power on VIN (+) and GND (−).")
print("  Without it the Maestro signals but servos never move.")
print("=" * 55)

print("\nTesting Maestro communication on channel 0 …", end=" ", flush=True)
_set_target(0, 1500)
time.sleep(0.06)
_pos = get_position_us(0)
if _pos is not None:
    print(f"✓  ch 0 replied: {_pos} µs")
else:
    print("✗  NO RESPONSE")
    print()
    print("  Maestro did not answer Get Position.  Check:")
    print("  1. Maestro Control Center → Serial → 'USB Dual Port'")
    print("  2. All channels set to mode 'Servo' (not Input/Output)")
    print("  3. USB cable is data-capable (not charge-only)")
    print()

leg_names = ['FL', 'ML', 'BL', 'FR', 'MR', 'BR']
active_label = ', '.join(f"Leg {i} ({leg_names[i]})" for i in ACTIVE_LEGS)
print(f"Active legs : {active_label}")
print(f"Active chans: {sorted(ACTIVE_CHANNELS)}")

for i in range(6):
    move_leg(i, 0, 0, 0)
send_legs()
print(f"Home position sent ({len(ACTIVE_LEGS)} leg(s), {len(ACTIVE_CHANNELS)} servo(s))\n")

HTML = """<!DOCTYPE html>
<html>
<head>
<title>Hexapod IK — 6 Legs</title>
<style>
  * { box-sizing: border-box; }
  body { font-family: Arial; max-width: 980px; margin: 30px auto; background: #1a1a2e; color: white; padding: 20px; }
  h1 { text-align: center; color: #0ff; margin-bottom: 4px; }
  .sub-title { text-align: center; color: #555; font-size: 12px; margin: 0 0 6px; }
  .side-header { font-size: 11px; font-weight: bold; letter-spacing: 1px; padding: 4px 10px; border-radius: 4px; margin: 10px 0 6px; display: inline-block; }
  .lh { background: #0e1a2e; color: #5dade2; }
  .rh { background: #0e2e1a; color: #2ecc71; }
  .legs { display: flex; gap: 10px; margin-bottom: 6px; }
  .leg { flex: 1; background: #16213e; padding: 12px; border-radius: 8px; min-width: 0; }
  .leg.right-leg { background: #162e1e; }
  .leg.inactive-leg { opacity: 0.35; pointer-events: none; }
  .leg h3 { margin: 0 0 1px; font-size: 13px; }
  .leg .sub { color: #555; font-size: 10px; margin: 0 0 8px; }
  .section { background: #16213e; padding: 14px; border-radius: 8px; margin-bottom: 12px; }
  .section h3 { margin: 0 0 10px; color: #f39c12; font-size: 14px; }
  .cal-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 0 20px; }
  .sg { margin: 7px 0; }
  .sg label { display: flex; justify-content: space-between; font-size: 11px; margin-bottom: 2px; }
  .sg input[type=range] { width: 100%; height: 16px; }
  .val { color: #0ff; font-weight: bold; min-width: 40px; text-align: right; font-size: 11px; }
  .row { display: flex; gap: 8px; }
  .row button { flex: 1; }
  button { width: 100%; padding: 10px; font-size: 14px; border: none; border-radius: 7px; cursor: pointer; margin-top: 6px; color: white; font-weight: bold; }
  .dis  { background: #e74c3c; }
  .walk { background: #27ae60; }
  .stop { background: #e67e22; }
  .status { text-align: center; margin-top: 10px; font-size: 12px; color: #2ecc71; }
  .fl-h { color: #5dade2; } .ml-h { color: #f39c12; } .bl-h { color: #e59866; }
  .fl-b { background:#1a3a5e; color:#5dade2; } .ml-b { background:#3a2a00; color:#f39c12; } .bl-b { background:#4a2a1a; color:#e59866; }
  .fr-h { color: #2ecc71; } .mr-h { color: #af7ac5; } .br-h { color: #e74c3c; }
  .fr-b { background:#1a3a22; color:#2ecc71; } .mr-b { background:#2a1a3a; color:#af7ac5; } .br-b { background:#3a1a1a; color:#e74c3c; }
  .badge { display:inline-block; padding:1px 5px; border-radius:4px; font-size:10px; font-weight:bold; margin-left:4px; }
  .ta { font-size:9px; color:#888; margin-left:4px; }
  .dpad { display:grid; grid-template-columns:repeat(3,68px); grid-template-rows:repeat(3,58px); gap:5px; justify-content:center; margin:12px auto 8px; }
  .dir-btn { background:#1a4a7a; font-size:24px; padding:0; margin:0; border-radius:8px; transition:background 0.08s, transform 0.08s; user-select:none; -webkit-user-select:none; }
  .dir-btn:hover { background:#2471a3; }
  .dir-active { background:#2980b9 !important; transform:scale(0.93) !important; box-shadow:0 0 10px #2980b9; }
  .dpad-center { background:#922b21; font-size:18px; padding:0; margin:0; border-radius:8px; }
  .dpad-center:hover { background:#c0392b; }
</style>
</head>
<body>
<h1>Hexapod — Full 6-Leg Tripod</h1>
<p class="sub-title">Tripod A (FL·BL·MR) · Tripod B (ML·FR·BR) · 35°|90°|145° mount angles</p>

<div class="side-header lh">◀ LEFT SIDE</div>
<div class="legs">
  <div class="leg" id="legdiv-0">
    <h3 class="fl-h">Front Left <span class="badge fl-b">35°</span><span class="ta">Tripod A</span></h3>
    <p class="sub">Ch 0,1,2</p>
    <div class="sg"><label>X swing <span class="val" id="v0x">0</span></label><input type="range" min="-150" max="150" value="0" id="s0x" oninput="setL(0,'x',this.value,'v0x')"></div>
    <div class="sg"><label>Y height <span class="val" id="v0y">0</span></label><input type="range" min="-100" max="100" value="0" id="s0y" oninput="setL(0,'y',this.value,'v0y')"></div>
    <div class="sg"><label>Z reach <span class="val" id="v0z">0</span></label><input type="range" min="-80" max="80" value="0" id="s0z" oninput="setL(0,'z',this.value,'v0z')"></div>
  </div>
  <div class="leg" id="legdiv-1">
    <h3 class="ml-h">Middle Left <span class="badge ml-b">90°</span><span class="ta">Tripod B</span></h3>
    <p class="sub">Ch 3,4,5</p>
    <div class="sg"><label>X swing <span class="val" id="v1x">0</span></label><input type="range" min="-150" max="150" value="0" id="s1x" oninput="setL(1,'x',this.value,'v1x')"></div>
    <div class="sg"><label>Y height <span class="val" id="v1y">0</span></label><input type="range" min="-100" max="100" value="0" id="s1y" oninput="setL(1,'y',this.value,'v1y')"></div>
    <div class="sg"><label>Z reach <span class="val" id="v1z">0</span></label><input type="range" min="-80" max="80" value="0" id="s1z" oninput="setL(1,'z',this.value,'v1z')"></div>
  </div>
  <div class="leg" id="legdiv-2">
    <h3 class="bl-h">Back Left <span class="badge bl-b">145°</span><span class="ta">Tripod A</span></h3>
    <p class="sub">Ch 6,7,8</p>
    <div class="sg"><label>X swing <span class="val" id="v2x">0</span></label><input type="range" min="-150" max="150" value="0" id="s2x" oninput="setL(2,'x',this.value,'v2x')"></div>
    <div class="sg"><label>Y height <span class="val" id="v2y">0</span></label><input type="range" min="-100" max="100" value="0" id="s2y" oninput="setL(2,'y',this.value,'v2y')"></div>
    <div class="sg"><label>Z reach <span class="val" id="v2z">0</span></label><input type="range" min="-80" max="80" value="0" id="s2z" oninput="setL(2,'z',this.value,'v2z')"></div>
  </div>
</div>

<div class="side-header rh">RIGHT SIDE ▶</div>
<div class="legs">
  <div class="leg right-leg" id="legdiv-3">
    <h3 class="fr-h">Front Right <span class="badge fr-b">-35°</span><span class="ta">Tripod B</span></h3>
    <p class="sub">Ch 9,10,11</p>
    <div class="sg"><label>X swing <span class="val" id="v3x">0</span></label><input type="range" min="-150" max="150" value="0" id="s3x" oninput="setL(3,'x',this.value,'v3x')"></div>
    <div class="sg"><label>Y height <span class="val" id="v3y">0</span></label><input type="range" min="-100" max="100" value="0" id="s3y" oninput="setL(3,'y',this.value,'v3y')"></div>
    <div class="sg"><label>Z reach <span class="val" id="v3z">0</span></label><input type="range" min="-80" max="80" value="0" id="s3z" oninput="setL(3,'z',this.value,'v3z')"></div>
  </div>
  <div class="leg right-leg" id="legdiv-4">
    <h3 class="mr-h">Middle Right <span class="badge mr-b">-90°</span><span class="ta">Tripod A</span></h3>
    <p class="sub">Ch 12,13,14</p>
    <div class="sg"><label>X swing <span class="val" id="v4x">0</span></label><input type="range" min="-150" max="150" value="0" id="s4x" oninput="setL(4,'x',this.value,'v4x')"></div>
    <div class="sg"><label>Y height <span class="val" id="v4y">0</span></label><input type="range" min="-100" max="100" value="0" id="s4y" oninput="setL(4,'y',this.value,'v4y')"></div>
    <div class="sg"><label>Z reach <span class="val" id="v4z">0</span></label><input type="range" min="-80" max="80" value="0" id="s4z" oninput="setL(4,'z',this.value,'v4z')"></div>
  </div>
  <div class="leg right-leg" id="legdiv-5">
    <h3 class="br-h">Back Right <span class="badge br-b">-145°</span><span class="ta">Tripod B</span></h3>
    <p class="sub">Ch 15,16,17</p>
    <div class="sg"><label>X swing <span class="val" id="v5x">0</span></label><input type="range" min="-150" max="150" value="0" id="s5x" oninput="setL(5,'x',this.value,'v5x')"></div>
    <div class="sg"><label>Y height <span class="val" id="v5y">0</span></label><input type="range" min="-100" max="100" value="0" id="s5y" oninput="setL(5,'y',this.value,'v5y')"></div>
    <div class="sg"><label>Z reach <span class="val" id="v5z">0</span></label><input type="range" min="-80" max="80" value="0" id="s5z" oninput="setL(5,'z',this.value,'v5z')"></div>
  </div>
</div>

<div class="section" style="background:#1a1e1a;">
  <h3 style="color:#2ecc71;">Coxa Trim Calibration</h3>
  <div class="cal-grid">
    <div>
      <div class="sg"><label class="fl-h">FL trim <span class="val" id="vtrim0">-10</span>°</label><input type="range" min="-45" max="45" value="-10" id="strim0" oninput="setTrim(0,this.value)"></div>
      <div class="sg"><label class="ml-h">ML trim <span class="val" id="vtrim1">+3</span>°</label><input type="range" min="-45" max="45" value="3" id="strim1" oninput="setTrim(1,this.value)"></div>
      <div class="sg"><label class="bl-h">BL trim <span class="val" id="vtrim2">-8</span>°</label><input type="range" min="-45" max="45" value="-8" id="strim2" oninput="setTrim(2,this.value)"></div>
    </div>
    <div>
      <div class="sg"><label class="fr-h">FR trim <span class="val" id="vtrim3">+3</span>°</label><input type="range" min="-45" max="45" value="3" id="strim3" oninput="setTrim(3,this.value)"></div>
      <div class="sg"><label class="mr-h">MR trim <span class="val" id="vtrim4">+7</span>°</label><input type="range" min="-45" max="45" value="7" id="strim4" oninput="setTrim(4,this.value)"></div>
      <div class="sg"><label class="br-h">BR trim <span class="val" id="vtrim5">-9</span>°</label><input type="range" min="-45" max="45" value="-9" id="strim5" oninput="setTrim(5,this.value)"></div>
    </div>
  </div>
</div>

<div class="section">
  <h3>Walking Gait</h3>
  <div class="sg">
    <label>Body height (0=home, +=higher, -=lower) <span class="val" id="vbody">0</span> mm</label>
    <input type="range" min="-150" max="120" value="0" oninput="gv('vbody',this.value,'body')">
  </div>
  <div class="sg">
    <label>Stance reach offset <span class="val" id="vstance">0</span> mm</label>
    <input type="range" min="-80" max="80" value="0" oninput="gv('vstance',this.value,'stance')">
  </div>
  <div class="sg">
    <label>Step length <span class="val" id="vstep">60</span> mm</label>
    <input type="range" min="10" max="150" value="60" oninput="gv('vstep',this.value,'step')">
  </div>
  <div class="sg">
    <label>Step height <span class="val" id="vheight">40</span> mm</label>
    <input type="range" min="5" max="100" value="40" oninput="gv('vheight',this.value,'height')">
  </div>
  <div class="sg">
    <label>Speed <span class="val" id="vspeed">1.0</span> cycles/s</label>
    <input type="range" min="2" max="40" value="10" oninput="gv('vspeed',this.value,'speed',true)">
  </div>
  <div class="row">
    <button class="walk" onclick="startWalk()">START WALKING</button>
    <button class="stop" onclick="stopWalk()">STOP</button>
  </div>
</div>

<div class="section" style="background:#16161e;">
  <h3 style="color:#2980b9;">Direction Control</h3>
  <p style="font-size:11px;color:#666;margin:0 0 4px;">Hold button or key. W+A/D = diagonal, W+arrows = wide turn.</p>
  <div class="dpad">
    <div></div>
    <button id="btn-fwd" class="dir-btn" onmousedown="dirPress(0,1,0,'btn-fwd')" onmouseup="dirRelease('btn-fwd')" onmouseleave="dirRelease('btn-fwd')" ontouchstart="dirPress(0,1,0,'btn-fwd');event.preventDefault()" ontouchend="dirRelease('btn-fwd')">▲<br><small>W</small></button>
    <div></div>
    <button id="btn-strafe-l" class="dir-btn" onmousedown="dirPress(-1,0,0,'btn-strafe-l')" onmouseup="dirRelease('btn-strafe-l')" onmouseleave="dirRelease('btn-strafe-l')" ontouchstart="dirPress(-1,0,0,'btn-strafe-l');event.preventDefault()" ontouchend="dirRelease('btn-strafe-l')">◄<br><small>A</small></button>
    <button class="dpad-center" onclick="stopWalk()">■</button>
    <button id="btn-strafe-r" class="dir-btn" onmousedown="dirPress(1,0,0,'btn-strafe-r')" onmouseup="dirRelease('btn-strafe-r')" onmouseleave="dirRelease('btn-strafe-r')" ontouchstart="dirPress(1,0,0,'btn-strafe-r');event.preventDefault()" ontouchend="dirRelease('btn-strafe-r')">►<br><small>D</small></button>
    <div></div>
    <button id="btn-back" class="dir-btn" onmousedown="dirPress(0,-1,0,'btn-back')" onmouseup="dirRelease('btn-back')" onmouseleave="dirRelease('btn-back')" ontouchstart="dirPress(0,-1,0,'btn-back');event.preventDefault()" ontouchend="dirRelease('btn-back')">▼<br><small>S</small></button>
    <div></div>
  </div>
  <div style="display:flex;gap:8px;margin:6px auto 2px;max-width:260px;">
    <button id="btn-turn-l" class="dir-btn" style="flex:1;height:52px;font-size:15px;" onmousedown="dirPress(0,0,-1,'btn-turn-l')" onmouseup="dirRelease('btn-turn-l')" onmouseleave="dirRelease('btn-turn-l')" ontouchstart="dirPress(0,0,-1,'btn-turn-l');event.preventDefault()" ontouchend="dirRelease('btn-turn-l')">↺ Turn L</button>
    <button id="btn-turn-r" class="dir-btn" style="flex:1;height:52px;font-size:15px;" onmousedown="dirPress(0,0,1,'btn-turn-r')" onmouseup="dirRelease('btn-turn-r')" onmouseleave="dirRelease('btn-turn-r')" ontouchstart="dirPress(0,0,1,'btn-turn-r');event.preventDefault()" ontouchend="dirRelease('btn-turn-r')">↻ Turn R</button>
  </div>
</div>

<button class="dis" onclick="disableAll()">DISABLE ALL SERVOS</button>
<div class="status" id="status">Ready</div>

<script>
var ACTIVE_LEGS = __ACTIVE_LEGS__;
var lx=[0,0,0,0,0,0], ly=[0,0,0,0,0,0], lz=[0,0,0,0,0,0];
var gp = {body:0, stance:0, step:60, height:40, speed:1.0};
var pendingLegs = {}, lastLegTime = {};
for (var i = 0; i < 6; i++) {
  if (ACTIVE_LEGS.indexOf(i) === -1) {
    var d = document.getElementById('legdiv-' + i);
    if (d) d.classList.add('inactive-leg');
  }
}
function fmt(v) { v=parseInt(v); return (v>0?'+':'')+v; }
function setL(leg, axis, val, vid) {
  if (ACTIVE_LEGS.indexOf(leg) === -1) return;
  document.getElementById(vid).innerText = fmt(val);
  if (axis==='x') lx[leg]=+val; else if (axis==='y') ly[leg]=+val; else lz[leg]=+val;
  var now = Date.now();
  if (!lastLegTime[leg] || now - lastLegTime[leg] >= 40) {
    lastLegTime[leg] = now;
    if (pendingLegs[leg]) { clearTimeout(pendingLegs[leg]); delete pendingLegs[leg]; }
    fetch('/leg?leg='+leg+'&x='+lx[leg]+'&y='+ly[leg]+'&z='+lz[leg]);
  } else {
    if (pendingLegs[leg]) clearTimeout(pendingLegs[leg]);
    var delay = 40 - (now - lastLegTime[leg]);
    pendingLegs[leg] = setTimeout(function(){ delete pendingLegs[leg]; lastLegTime[leg] = Date.now(); fetch('/leg?leg='+leg+'&x='+lx[leg]+'&y='+ly[leg]+'&z='+lz[leg]); }, delay);
  }
}
function gv(vid, val, key, isSpeed) {
  if (isSpeed) { gp.speed = parseFloat(val)/10; document.getElementById(vid).innerText = gp.speed.toFixed(1); }
  else { gp[key] = parseInt(val); document.getElementById(vid).innerText = fmt(val); }
  sendGait();
}
function sendGait() { fetch('/gait?body='+gp.body+'&stance='+gp.stance+'&step='+gp.step+'&height='+gp.height+'&speed='+gp.speed); }
function startWalk() { sendGait(); fetch('/walk?on=1').then(function(){ document.getElementById('status').innerText = 'Walking'; }); }
function stopWalk() { fetch('/walk?on=0').then(function(){ for(var i=0;i<6;i++){['x','y','z'].forEach(function(a){document.getElementById('s'+i+a).value=0;document.getElementById('v'+i+a).innerText='0';});} lx=[0,0,0,0,0,0];ly=[0,0,0,0,0,0];lz=[0,0,0,0,0,0]; document.getElementById('status').innerText='Stopped'; }); }
function setTrim(leg, val) { val=parseInt(val); document.getElementById('vtrim'+leg).innerText=(val>0?'+':'')+val; fetch('/trim?leg='+leg+'&coxa='+val); }
function disableAll() { fetch('/walk?on=0'); fetch('/cmd?c=DA').then(function(){ document.getElementById('status').innerText='Disabled'; }); }
var activeDirBtn = null;
var keyDirMap = { KeyW:'btn-fwd', KeyS:'btn-back', KeyA:'btn-strafe-l', KeyD:'btn-strafe-r', ArrowUp:'btn-fwd', ArrowDown:'btn-back', ArrowLeft:'btn-turn-l', ArrowRight:'btn-turn-r' };
var keyDirVec = { KeyW:[0,1,0], KeyS:[0,-1,0], KeyA:[-1,0,0], KeyD:[1,0,0], ArrowUp:[0,1,0], ArrowDown:[0,-1,0], ArrowLeft:[0,0,-1], ArrowRight:[0,0,1] };
var heldKeys = {}, stopTimer = null;
var dirLabels = { 'btn-fwd':'Forward ▲', 'btn-back':'Backward ▼', 'btn-strafe-l':'Strafe Left ◄', 'btn-strafe-r':'Strafe Right ►', 'btn-turn-l':'Turn Left ↺', 'btn-turn-r':'Turn Right ↻' };
function dirPress(dx, dz, turn, btnId) { if(activeDirBtn&&activeDirBtn!==btnId) document.getElementById(activeDirBtn).classList.remove('dir-active'); activeDirBtn=btnId; document.getElementById(btnId).classList.add('dir-active'); fetch('/dir?dx='+dx+'&dz='+dz+'&turn='+turn+'&on=1').then(function(){ document.getElementById('status').innerText=dirLabels[btnId]||'Moving'; }); }
function dirRelease(btnId) { if(activeDirBtn!==btnId)return; activeDirBtn=null; document.getElementById(btnId).classList.remove('dir-active'); fetch('/dir?dx=0&dz=0&turn=0&on=0').then(function(){ document.getElementById('status').innerText='Stopping...'; }); }
function updateKeyDir() { var dx=0,dz=0,turn=0,anyHeld=false; for(var code in heldKeys){var v=keyDirVec[code];if(v){dx+=v[0];dz+=v[1];turn+=v[2];anyHeld=true;}} dx=Math.max(-1,Math.min(1,dx));dz=Math.max(-1,Math.min(1,dz));turn=Math.max(-1,Math.min(1,turn)); Object.keys(keyDirMap).forEach(function(code){var btn=document.getElementById(keyDirMap[code]);if(btn)btn.classList.toggle('dir-active',!!heldKeys[code]);}); if(anyHeld){if(stopTimer){clearTimeout(stopTimer);stopTimer=null;} fetch('/dir?dx='+dx+'&dz='+dz+'&turn='+turn+'&on=1'); var parts=[]; if(dz>0)parts.push('Forward');if(dz<0)parts.push('Backward');if(dx<0)parts.push('Strafe L');if(dx>0)parts.push('Strafe R');if(turn<0)parts.push('Turn L');if(turn>0)parts.push('Turn R'); document.getElementById('status').innerText=parts.length?parts.join(' + '):'Moving'; } else { if(stopTimer)clearTimeout(stopTimer); stopTimer=setTimeout(function(){stopTimer=null;fetch('/dir?dx=0&dz=0&turn=0&on=0');document.getElementById('status').innerText='Stopped';},150); } }
document.addEventListener('keydown',function(e){if(heldKeys[e.code]||!keyDirVec[e.code])return;e.preventDefault();heldKeys[e.code]=true;updateKeyDir();});
document.addEventListener('keyup',function(e){if(!heldKeys[e.code]||!keyDirVec[e.code])return;delete heldKeys[e.code];updateKeyDir();});
</script>
</body>
</html>"""

HTML = HTML.replace('__ACTIVE_LEGS__', str(ACTIVE_LEGS))

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        global gait_running, gait_stance, gait_step_len, gait_step_h, gait_body_h, gait_speed, gait_dir_x, gait_dir_z, gait_turn, gait_thread
        parsed = urllib.parse.urlparse(self.path)
        params = urllib.parse.parse_qs(parsed.query)
        if parsed.path == '/trim':
            leg = int(params.get('leg', [0])[0])
            if 0 <= leg < 6:
                coxa_trims[leg] = float(params.get('coxa', [0])[0])
            with gait_lock:
                running = gait_running; bh = gait_body_h; stance = gait_stance
            if not running and 0 <= leg < 6:
                move_leg(leg, 0, bh, stance); send_leg_only(leg)
            self._ok()
        elif parsed.path == '/leg':
            leg = int(params.get('leg', [0])[0])
            x = float(params.get('x', [0])[0]); y = float(params.get('y', [0])[0]); z = float(params.get('z', [0])[0])
            with gait_lock:
                running = gait_running
            if not running and 0 <= leg < 6:
                move_leg(leg, x, y, z); send_leg_only(leg)
            self._ok()
        elif parsed.path == '/gait':
            with gait_lock:
                gait_body_h = 35.0 - float(params.get('body', [0])[0])
                gait_stance = float(params.get('stance', [0])[0])
                gait_step_len = float(params.get('step', [60])[0])
                gait_step_h = float(params.get('height', [40])[0])
                gait_speed = float(params.get('speed', [1.0])[0])
                running = gait_running; bh = gait_body_h; stance = gait_stance
            if not running:
                for i in range(6): move_leg(i, 0, bh, stance)
                send_legs()
            self._ok()
        elif parsed.path == '/walk':
            on = params.get('on', ['0'])[0] == '1'
            start_thread = False
            with gait_lock:
                gait_running = on
            if on and (gait_thread is None or not gait_thread.is_alive()):
                start_thread = True
            if start_thread:
                gait_thread = threading.Thread(target=gait_loop, daemon=True); gait_thread.start()
            self._ok()
        elif parsed.path == '/dir':
            dx = float(params.get('dx', [0])[0]); dz = float(params.get('dz', [0])[0]); turn = float(params.get('turn', [0])[0])
            on = params.get('on', [''])[0]
            start_thread = False
            with gait_lock:
                gait_dir_x = dx; gait_dir_z = dz; gait_turn = turn
                if on == '1':
                    gait_running = True
                    if gait_thread is None or not gait_thread.is_alive(): start_thread = True
                elif on == '0':
                    gait_running = False
            if start_thread:
                gait_thread = threading.Thread(target=gait_loop, daemon=True); gait_thread.start()
            self._ok()
        elif parsed.path == '/cmd' and params.get('c', [''])[0] == 'DA':
            with gait_lock: gait_running = False
            time.sleep(0.1); disable_all()
            self._ok()
        else:
            self.send_response(200); self.send_header('Content-Type', 'text/html'); self.end_headers()
            self.wfile.write(HTML.encode())
    def _ok(self):
        self.send_response(200); self.send_header('Content-Type', 'text/plain'); self.end_headers()
        self.wfile.write(b"OK")
    def log_message(self, format, *args):
        pass

print("\n6-Leg Hexapod Controller running!")
print("Open browser to: http://localhost:8080")
print("Press Ctrl+C to stop\n")
try:
    server = HTTPServer(('0.0.0.0', 8080), Handler)
    server.serve_forever()
except KeyboardInterrupt:
    with gait_lock: gait_running = False
    time.sleep(0.1); disable_all(); ser.close()
    print("\nStopped.")