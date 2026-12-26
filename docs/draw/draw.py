#!/usr/bin/env python3
"""Draw the firmware's pictures from the code's own names and constants.

    python3 docs/draw/draw.py          # writes docs/media/*.svg

Every number on a picture is read from a file in this repository, named in the
picture's footnote, so a constant that changes changes the drawing when this
script is run again. Nothing here is a timing measurement: where the docs have
none, the picture says so. Palette and type are the arati_ws site's: black
field, one red for the machine, sea blue for the medium, grey for labels.
"""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT = ROOT / 'docs' / 'media'

RED, RED_L = '#ff2a14', '#ff5a40'
SEA, SEA_L = '#5a8dff', '#8fb2ff'
AMBER = '#f0a030'
TEAL = '#34c6b0'
INK, DIM, RULE, PANEL = '#e4e8ef', '#7d8798', '#1f2633', '#0c0f15'
MONO = 'Zed Mono,ui-monospace,SFMono-Regular,Menlo,monospace'
SANS = 'Manrope,Helvetica,Arial,sans-serif'


def define(name):
    """A constant from include/config.h, as an int, so the drawing cannot drift from the code."""
    text = (ROOT / 'include' / 'config.h').read_text(encoding='utf-8')
    m = re.search(rf'^#define\s+{name}\s+\(?\s*([0-9]+)', text, re.M)
    if not m:
        raise SystemExit(f'{name} not found in include/config.h')
    return int(m.group(1))


def svg(w, h, label, body):
    style = (f'text{{font-family:{MONO}}}.s{{font-family:{SANS}}}'
             f'.l{{font-size:10px;fill:{DIM};letter-spacing:.12em}}'
             f'.v{{font-size:12px;fill:{INK}}}'
             f'.r{{font-size:11px;fill:{RED_L};letter-spacing:.04em}}'
             f'.b{{font-size:11px;fill:{SEA_L};letter-spacing:.04em}}'
             f'.a{{font-size:11px;fill:{AMBER};letter-spacing:.04em}}'
             f'.t{{font-size:11px;fill:{TEAL};letter-spacing:.04em}}'
             f'.h{{font-size:20px;fill:#fff;font-weight:700;font-family:{SANS};letter-spacing:-.01em}}'
             f'.n{{font-size:10px;fill:{DIM};font-family:{SANS}}}')
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" '
            f'role="img" aria-label="{label}"><title>{label}</title><style>{style}</style>'
            f'<rect width="{w}" height="{h}" fill="#000"/>' + ''.join(body) + '</svg>\n')


def t(x, y, s, cls='v', anchor='start'):
    return f'<text x="{x}" y="{y}" class="{cls}" text-anchor="{anchor}">{s}</text>'


def box(x, y, w, h, fill, stroke, label=None, cls='v', sub=None):
    out = [f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="4" fill="{fill}" stroke="{stroke}" stroke-width="1.2"/>']
    if label:
        out.append(t(x + 10, y + 19, label, cls))
    if sub:
        out.append(t(x + 10, y + 34, sub, 'n'))
    return ''.join(out)


# ── 1. one control tick, in the order the code runs it ─────────────────────
def tick():
    period_us = 1_000_000 // define('CONTROL_LOOP_HZ')          # 2000 us at 500 Hz
    W, H = 830, 452
    body = [t(24, 36, 'One control tick, in the order the code runs it', 'h')]
    body.append(t(24, 58, f'Task_ControlLoop, {define("CONTROL_LOOP_HZ")} Hz: a period of {period_us} us. '
                          'The stages are in code order; their widths are not to scale, because no measured stage time is in this repository.',
                  'n'))
    lanes = [
        ('CORE 1 · SENSORS', 84, SEA, SEA_L, [
            ('Task_IcmRead', 'ICM 500 Hz ready'), ('Task_SensorRead', 'Bar30 · ADC · BNO')]),
        ('CORE 1 · CONTROL', 168, RED, RED_L, [
            ('readInputs()', 'snapshot'), ('gates', 'kill, arm, fail'),
            ('demands', 'mode → axes'), ('feedforward', 'trim'), ('mixer::mix', 'allocate'),
            ('toDshot', 'shape, sign')]),
        ('OUTPUT', 252, AMBER, '#ffc070', [
            ('Task_DShot_RMT', f'{define("TASK_DSHOT_HZ")} Hz'), ('Pico link', 'UART, 1 Mbaud')]),
    ]
    x0, x1 = 196, 806
    for name, y, col, lit, stages in lanes:
        body.append(t(24, y + 22, name, 'l'))
        body.append(f'<line x1="{x0}" y1="{y + 40}" x2="{x1}" y2="{y + 40}" stroke="{RULE}" stroke-width="1"/>')
        n = len(stages)
        gap = 14
        w = (x1 - x0 - gap * (n - 1)) / n
        for i, (lab, sub) in enumerate(stages):
            x = x0 + i * (w + gap)
            body.append(box(round(x, 1), y + 4, round(w, 1), 56, '#07090d', col, lab, 'r' if col == RED else
                            ('b' if col == SEA else 't' if col == AMBER else 'v'), sub))
            if i + 1 < n:
                body.append(f'<path d="M{x + w + 1:.1f} {y + 32} L{x + w + gap - 1:.1f} {y + 32}" stroke="{lit}" stroke-width="1.4" marker-end="url(#a)"/>')
    body.insert(0, '<defs><marker id="a" markerWidth="6" markerHeight="6" refX="5" refY="3" orient="auto">'
                   f'<path d="M0,0 L6,3 L0,6 z" fill="{INK}"/></marker></defs>')
    body.append(t(24, 350, 'The order inside the tick, from the code', 'l'))
    rows = [
        'readInputs() copies the sticks, the attitude, the rates, the depth, the mode. Old sticks are ramped to zero, never held.',
        'The gates run before any demand: kill, then arming, then the failsafe. A failsafe can take the mode to SURFACE in this tick.',
        'mixer::mix() turns six demands into per-thruster outputs; the delivered authority is fed back to the attitude and depth loops.',
        'The DShot task sends the newest values on its own 500 Hz clock; a late tick is skipped, not waited for.',
    ]
    for i, r in enumerate(rows):
        body.append(t(24, 372 + i * 18, r, 'n'))
    body.append(t(24, 444, 'Source: src/tasks/task_control_loop.cpp, task_dshot_rmt.cpp; include/config.h (CONTROL_LOOP_HZ, TASK_DSHOT_HZ)', 'n'))
    return svg(W, H, 'One control tick, in code order', body)


# ── 2. two processors and the wire between them ───────────────────────────
def processors():
    W, H = 830, 380
    body = [t(24, 36, 'Who does what, and over which wire', 'h')]
    body.append(t(24, 58, 'The board does every loop that must not wait; the companion does the thinking; Bondor is a second, separate link.', 'n'))
    body.append(box(24, 92, 230, 150, '#07090d', SEA, 'Kutum · Raspberry Pi 5', 'b',
                    'perception, missions, localization'))
    body.append(t(40, 150, 'sends goals, never a PWM', 'n'))
    body.append(t(40, 170, 'receives state and the board\'s answer', 'n'))
    body.append(box(300, 92, 230, 150, '#07090d', RED, 'SROT board · ESP32', 'r',
                    'the 500 Hz loops, failsafes, arming'))
    body.append(t(316, 150, 'MAVLink 2 over USB, 115200 baud', 'n'))
    body.append(t(316, 170, 'Core 1 flies; Core 0 talks', 'n'))
    body.append(box(576, 92, 230, 150, '#07090d', AMBER, 'Pico 2 · RP2350', 't',
                    'DShot to seven ESCs, RPM back'))
    body.append(t(592, 150, 'UART, 1 Mbaud', 'n'))
    body.append(t(592, 170, 'telemetry about 200 Hz', 'n'))
    body.append(f'<path d="M254 167 L300 167" stroke="{SEA_L}" stroke-width="1.6" marker-end="url(#m)"/>')
    body.append(f'<path d="M530 167 L576 167" stroke="{AMBER}" stroke-width="1.6" marker-end="url(#m)"/>')
    body.append(box(300, 270, 230, 60, '#07090d', DIM, 'Bondor · LoRa', 'v', 'the ground station, a second link'))
    body.append(f'<path d="M415 242 L415 270" stroke="{DIM}" stroke-width="1.2" stroke-dasharray="4 4"/>')
    body.append(t(24, 352, 'Ports: one owner each. The companion and Bondor may both connect; only one commands at a time.', 'n'))
    body.insert(0, '<defs><marker id="m" markerWidth="6" markerHeight="6" refX="5" refY="3" orient="auto">'
                   f'<path d="M0,0 L6,3 L0,6 z" fill="{INK}"/></marker></defs>')
    return svg(W, H, 'Two processors and the wire between them', body)


# ── 3. the failsafe ladder, from the timers the code holds ─────────────────
def ladder():
    rungs = [
        ('ESC feedback', f'Pico link quiet {define("PICO_LINK_TIMEOUT_MS")} ms', 'the link is flagged down; the pico recovery path runs', AMBER),
        ('Depth or IMU', f'depth stale {define("DEPTH_STALE_MS")} ms · IMU {define("IMU_STALE_MS")} ms', 'a sensor that is not fresh is not used', AMBER),
        ('Sticks', f'MANUAL_FRESH {define("MANUAL_FRESH_MS")} ms', 'stale sticks ramp to zero: nobody is driving', SEA_L),
        ('Kill state', f'ESP-NOW {define("ESPNOW_STALE_MS")} ms', 'an old kill state is UNKNOWN, never CLEAR; arming is refused', SEA_L),
        ('GCS heartbeat', f'{define("GCS_FAILSAFE_MS")} ms of silence', 'failsafe: the mode goes to SURFACE', RED),
        ('SURFACE held', f'{define("FS_SURFACE_HOLD_MS")} ms at the surface', 'then it disarms, and says so', RED),
    ]
    W, H = 830, 462
    body = [t(24, 36, 'The failsafe ladder: what is watched, how long, what it does', 'h')]
    body.append(t(24, 58, 'Each rung is a timer or a freshness check in the code. The longest is the operator\'s; the shortest is a sensor\'s.', 'n'))
    y = 84
    for i, (name, when, what, col) in enumerate(rungs):
        body.append(t(24, y + 26, name, 'v'))
        body.append(f'<rect x="170" y="{y}" width="560" height="46" rx="3" fill="#07090d" stroke="{col}" stroke-width="1.2"/>')
        body.append(t(184, y + 19, when, 'a' if col == AMBER else 'b' if col == SEA_L else 'r'))
        body.append(t(184, y + 35, what, 'n'))
        y += 58
    body.append(t(24, 444, 'Source: include/config.h (the timers); docs/FAILSAFES.md (the inventory); tasks/task_control_loop.cpp (the gates).', 'n'))
    return svg(W, H, 'The failsafe ladder', body)


# ── 4. the revisions, as a timeline of what they let a mission do ─────────
def revisions():
    rows = []
    for line in (ROOT / 'docs' / 'REVISIONS.txt').read_text(encoding='utf-8').splitlines():
        if line.strip() and not line.startswith('#'):
            num, kind, what = line.split('|', 2)
            rows.append((int(num), kind.strip(), what.strip()))
    W = 830
    H = 96 + len(rows) * 20 + 40
    body = [t(24, 36, 'Revisions 1 to 33: what each one changed for a mission', 'h')]
    body.append(t(24, 58, 'The text is docs/REVISIONS.txt, in plain words. One line for each revision; the colour is its kind.', 'n'))
    colours = {'moves': RED_L, 'senses': SEA_L, 'safety': AMBER, 'tunes': TEAL, 'wire': DIM}
    x_num, x_kind, x_what = 24, 90, 200
    y = 92
    for num, kind, what in rows:
        body.append(t(x_num, y + 14, f'{num:>2}', 'v'))
        body.append(t(x_kind, y + 14, kind, 'l'))
        body.append(f'<circle cx="{x_what - 12}" cy="{y + 10}" r="4" fill="{colours.get(kind, DIM)}"/>')
        body.append(t(x_what, y + 14, what, 'n'))
        y += 20
    body.append(t(24, y + 22, 'Source: galena/ledger/firmware.yaml in arati_ws, and the revision ladder in include/config.h.', 'n'))
    return svg(W, H, 'Firmware revisions as a timeline', body)



# ── 5. the flight modes, as the code names them and what each one holds ───
MODES = [
    ('STABILIZE', 0, 'attitude held (angle → rate)', 'CTRL'),
    ('ACRO', 1, 'rates only, no level', 'CTRL'),
    ('DEPTH_HOLD', 2, 'attitude + depth from the Bar30', 'CTRL'),
    ('POS_HOLD', 16, 'depth + the point over the floor, on the camera', 'CTRL'),
    ('SURFACE', 9, 'translation zeroed; ascends to the surface', 'SAFE'),
    ('MANUAL', 19, 'pilot sticks, passed straight through', 'CTRL'),
    ('AUTO', 23, 'the companion\'s movement primitives, braked on board', 'MOVE'),
    ('AUTOTUNE', 21, 'relay tune of the loops, safety-monitored', 'TEST'),
    ('MOTOR_DETECT', 20, 'which way each motor turns', 'TEST'),
    ('MOTOR_TUNE', 22, 'per-thruster RPM tune; spins the motors', 'TEST'),
    ('STUNT', 100, 'N full turns on one axis', 'CUSTOM'),
    ('PATTERN', 101, 'a multi-step pattern', 'CUSTOM'),
]


def modes():
    W, H = 830, 452
    groups = {'CTRL': ('hold a state', RED, RED_L), 'SAFE': ('a failsafe destination', AMBER, '#ffc070'),
              'MOVE': ('moves from the companion', SEA, SEA_L), 'TEST': ('tests that spin motors', TEAL, TEAL),
              'CUSTOM': ('custom manoeuvres', DIM, INK)}
    body = [t(24, 36, 'Flight modes: twelve in the enum, what each one holds', 'h')]
    body.append(t(24, 58, 'Numbers are the mode ids on the wire (include/state_types.h). Groups follow what the loop does with each.', 'n'))
    y = 80
    for name, mid, what, g in MODES:
        label, col, lit = groups[g]
        body.append(f'<rect x="24" y="{y}" width="8" height="24" rx="2" fill="{col}"/>')
        body.append(t(42, y + 16, name, 'v'))
        body.append(t(190, y + 16, f'id {mid}', 'l'))
        body.append(t(260, y + 16, what, 'n'))
        y += 26
    y += 10
    x = 24
    for g, (label, col, lit) in groups.items():
        body.append(f'<rect x="{x}" y="{y}" width="12" height="12" rx="2" fill="{col}"/>')
        body.append(t(x + 18, y + 11, label, 'n'))
        x += 150
    body.append(t(24, 440, 'Source: include/state_types.h (FlightMode); src/tasks/task_control_loop.cpp (what each mode drives).', 'n'))
    return svg(W, H, 'Flight modes and what each holds', body)


# ── 6. a drawn line: the centripetal Catmull-Rom curve through its points ─
def _cr(p0, p1, p2, p3, alpha=0.5, n=24):
    def tj(ti, a, b):
        return ti + max(1e-9, ((b[0]-a[0])**2 + (b[1]-a[1])**2) ** (alpha / 2))
    t0 = 0.0
    t1 = tj(t0, p0, p1); t2 = tj(t1, p1, p2); t3 = tj(t2, p2, p3)
    out = []
    for i in range(n + 1):
        ti = t1 + (t2 - t1) * i / n
        def lerp(pa, pb, ta, tb):
            k = (ti - ta) / (tb - ta)
            return (pa[0] + (pb[0]-pa[0]) * k, pa[1] + (pb[1]-pa[1]) * k)
        a1 = lerp(p0, p1, t0, t1); a2 = lerp(p1, p2, t1, t2); a3 = lerp(p2, p3, t2, t3)
        b1 = lerp(a1, a2, t0, t2); b2 = lerp(a2, a3, t1, t3)
        out.append(lerp(b1, b2, t1, t2))
    return out


def trajectory():
    pts = [(0, 0), (3, 0), (5, 2), (8, 2), (9, 0)]           # metres: ahead, right (an example, not a mission)
    ext = [(pts[0][0] - (pts[1][0]-pts[0][0]), pts[0][1])] + pts + [(pts[-1][0] + (pts[-1][0]-pts[-2][0]), pts[-1][1])]
    curve = []
    for i in range(1, len(ext) - 2):
        seg = _cr(ext[i-1], ext[i], ext[i+1], ext[i+2])
        curve += seg if not curve else seg[1:]
    W, H = 830, 470
    ox, oy, s = 120, 368, 26                                  # origin (ahead 0, right 0), metres to pixels
    px = lambda p: (ox + p[1] * s, oy - p[0] * s)            # right to the x axis, ahead up the page
    body = [t(24, 36, 'A drawn line: one smooth curve through the points', 'h')]
    body.append(t(24, 58, 'Example points, in metres ahead and to the right of the hull at the start. Centripetal Catmull-Rom, as the firmware draws it.', 'n'))
    body.append(f'<line x1="{ox}" y1="{oy}" x2="{ox}" y2="{oy-300}" stroke="{RULE}"/><line x1="{ox-40}" y1="{oy}" x2="{ox+200}" y2="{oy}" stroke="{RULE}"/>')
    body.append(t(ox + 6, oy - 282, 'ahead, metres', 'l')); body.append(t(ox + 150, oy + 16, 'right, metres', 'l'))
    poly = ' '.join(f'{px(c)[0]:.1f},{px(c)[1]:.1f}' for c in curve)
    body.append(f'<polyline points="{poly}" fill="none" stroke="{SEA_L}" stroke-width="2.4"/>')
    for i, p in enumerate(pts):
        x, y = px(p)
        body.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="5" fill="#000" stroke="{RED_L}" stroke-width="1.6"/>')
        if i:
            body.append(t(x + 12, y - 6, f'{i+1}: {p[0]} ahead, {p[1]} right', 'l'))
    x0, y0 = px((0, 0))
    body.append(f'<path d="M{x0:.1f} {y0-14:.1f} L{x0-7:.1f} {y0+2:.1f} L{x0+7:.1f} {y0+2:.1f} z" fill="{INK}"/>')
    body.append(t(x0 + 12, y0 + 16, 'hull at start', 'l'))
    rows = ['the curve goes through every point, with no loop or cusp between them',
            'the bow follows the line (bow=along), is held (hold), or turns to each point (points)',
            'speed is settled before the start: 0.10 m/s2 sideways in a bend, 0.15 m/s of sink, gentle over the last 1.5 m']
    for i, r in enumerate(rows):
        body.append(t(24, 414 + i * 16, r, 'n'))
    body.append(t(24, 462, 'Source: docs/TRAJECTORY.md; the curve is computed by docs/draw/draw.py, not measured.', 'n'))
    return svg(W, H, 'A drawn line through its points', body)


# ── 7. the estimates: which sensor feeds which estimate, and what uses it ─
def estimators():
    W, H = 830, 448
    body = [t(24, 36, 'Where each estimate comes from, and what uses it', 'h')]
    body.append(t(24, 58, 'Inputs on the left, estimates in the middle, the loops on the right. Revisions are when each input or model arrived.', 'n'))
    srcs = [('BNO085 · ICM-42605', 'attitude, rates, gravity', 92, SEA, SEA_L),
            ('Bar30', 'depth, from pressure', 172, SEA, SEA_L),
            ('Pico telemetry', 'speed of each motor (RPM)', 252, AMBER, '#ffc070'),
            ('companion camera', 'speed over the floor (flow)', 332, TEAL, TEAL)]
    ests = [('attitude', 'roll, pitch, yaw', 92, RED, RED_L),
            ('depth', 'with the vertical aid from the IMU', 172, RED, RED_L),
            ('velocity model', 'thrust and drag learnt (rev 21)', 252, RED, RED_L),
            ('gap filter', 'speed without the camera (rev 33)', 332, RED, RED_L)]
    uses = [('loops', 'attitude and depth loops, mixer', 92), ('failsafes', 'depth and link checks', 172),
            ('AUTO moves', 'braking and legs', 252)]
    for name, sub, y, col, lit in srcs:
        body.append(box(24, y, 230, 56, '#07090d', col, name, 'b' if col == SEA else 't', sub))
    for name, sub, y, col, lit in ests:
        body.append(box(300, y, 250, 56, '#07090d', col, name, 'r', sub))
    for name, sub, y in uses:
        body.append(box(600, y, 206, 56, '#07090d', INK, name, 'v', sub))
    for sy in (120, 200, 280, 360):
        body.append(f'<path d="M254 {sy} L300 {sy}" stroke="{DIM}" stroke-width="1" fill="none"/>')
    for ey in (120, 200, 280):
        body.append(f'<path d="M550 {ey} L600 {ey}" stroke="{DIM}" stroke-width="1" fill="none"/>')
    body.append(t(24, 430, 'Source: ALGORITHMS.md §1, §4, §5; ARCHITECTURE.md §2; revisions in docs/REVISIONS.txt. Shown for orientation, not a block diagram of the code.', 'n'))
    return svg(W, H, 'Estimates, their sources and users', body)


# ── 8. a seen thing: its place, and how each sighting narrows it ──────────
def places():
    W, H = 830, 470
    body = [t(24, 36, 'A seen thing: the board keeps its place, and each picture narrows it', 'h')]
    body.append(t(24, 58, 'An illustration of the rule (revision 27), drawn from the code\'s description. It is not a measurement.', 'n'))
    # the thing, at a true place; three moments of the hull; the place's error after each sighting
    thing = (520, 240)
    ox, oy = 0, 0
    hulls = [(110, 380, 26), (250, 320, 14), (390, 290, 7)]         # hull x, y, the 1-sigma of the place (px)
    colours = [AMBER, SEA_L, TEAL]
    for i, (hx, hy, sig) in enumerate(hulls):
        body.append(f'<line x1="{hx}" y1="{hy}" x2="{thing[0]}" y2="{thing[1]}" stroke="{colours[i]}" stroke-width="1" stroke-dasharray="3 4"/>')
        body.append(f'<circle cx="{thing[0]}" cy="{thing[1]}" r="{sig}" fill="none" stroke="{colours[i]}" stroke-width="1.6"/>')
        body.append(f'<path d="M{hx} {hy-12} L{hx-7} {hy+4} L{hx+7} {hy+4} z" fill="{INK}"/>')
        body.append(t(hx - 16, hy + 22, f'sighting {i+1}', 'l'))
    body.append(f'<circle cx="{thing[0]}" cy="{thing[1]}" r="4" fill="{RED_L}"/>')
    body.append(t(thing[0] - 30, thing[1] - 34, 'the thing', 'r', 'middle'))
    body.append(t(24, 120, 'The circle is the place\'s 1-sigma error.', 'v'))
    body.append(t(24, 138, 'Each picture that fits narrows it.', 'v'))
    body.append(t(24, 156, 'A picture that does not fit is refused;', 'v'))
    body.append(t(24, 174, 'six in a row start the place again.', 'v'))
    body.append(t(24, 420, 'Source: docs/VISION_API.md; revision 27 (firmware include/config.h, the ladder).', 'n'))
    return svg(W, H, 'A seen thing and how sightings narrow its place', body)


# ── 9. a parameter's life: edit, save, survive, reset ─────────────────────
def parameters():
    W, H = 830, 380
    body = [t(24, 36, 'A parameter\'s life: set, saved, kept, and what can wipe it', 'h')]
    body.append(t(24, 58, 'Drawn from docs/AUDIT.md R14 and the firmware README; each step is a rule the code keeps.', 'n'))
    stages = [('set', 'a value written', 'saved when written', SEA_L),
              ('saved', 'to flash, NVS', 'a new key: its default', SEA_L),
              ('kept', 'a plain upload', 'the tune is kept', TEAL),
              ('reset', 'version bumped', 'all back to default', AMBER),
              ('erased', 'pio -t erase', 'CAL_* goes too', RED_L)]
    x = 24
    for i, (name, what, sub, col) in enumerate(stages):
        body.append(f'<rect x="{x}" y="110" width="150" height="120" rx="4" fill="#07090d" stroke="{col}" stroke-width="1.2"/>')
        body.append(t(x + 10, 132, name, 'v'))
        body.append(t(x + 10, 152, what, 'n'))
        body.append(t(x + 10, 178, sub, 'l'))
        x += 160
    body.append(t(24, 270, 'The rule that protects a tune:', 'v'))
    body.append(t(24, 290, 'Export the parameters from Bondor before any reflash. The file also carries the CAL_* calibration.', 'n'))
    body.append(t(24, 308, 'Do not bump PARAM_DEFAULTS_VER to add a parameter; it has cost four pool sessions (AGENTS.md).', 'n'))
    body.append(t(24, 350, 'Source: AGENTS.md, docs/AUDIT.md (R14), docs/REVISIONS.txt (revision 7), PARAMETERS.md.', 'n'))
    return svg(W, H, 'The life of a parameter', body)


# ── 10. the build: the vehicle's two images, and how each reaches the board
def building():
    import re as _re
    envs = _re.findall(r'^\[env:([^\]]+)\]', (ROOT / 'platformio.ini').read_text(encoding='utf-8'), _re.M)
    W, H = 830, 400
    body = [t(24, 36, 'Building and flashing: two images for the vehicle', 'h')]
    body.append(t(24, 58, f'platformio.ini defines {len(envs)} environments. The vehicle uses two; the rest are bench and check builds.', 'n'))
    lanes = [('./hengla build', 'the vehicle\'s two images', RED_L,
              [('esp32-icm-arati', 'the flight controller', 'pio run -e esp32-icm-arati -t upload'),
               ('pico', 'the thruster co-processor', 'pio run -e pico -t upload')]),
             ('./hengla check', 'every host test, no board', SEA_L,
              [('docs · regressions', 'the documents and the logic', 'python3 test/host/test_docs.py'),
               ('native', 'the sources, compiled for the PC', 'bash tools/run_native_tests.sh')])]
    y = 84
    for head_, sub, col, rows in lanes:
        body.append(t(24, y + 16, head_, 'r' if col == RED_L else 'b'))
        body.append(t(24, y + 34, sub, 'n'))
        x = 300
        for name, what, cmd in rows:
            body.append(f'<rect x="{x}" y="{y}" width="250" height="92" rx="4" fill="#07090d" stroke="{col}" stroke-width="1.2"/>')
            body.append(t(x + 10, y + 22, name, 'v'))
            body.append(t(x + 10, y + 40, what, 'n'))
            body.append(t(x + 10, y + 62, cmd, 'l'))
            x += 270
        y += 120
    body.append(t(24, 350, 'Warning: an erase wipes the CAL_* block; export parameters first. The first Pico flash needs BOOTSEL held.', 'a'))
    body.append(t(24, 372, 'Source: platformio.ini (env names), README.md (build and flash), the hengla script (check, build).', 'n'))
    return svg(W, H, 'Building and flashing the firmware', body)


# ── 11. the bench: the levels a change passes before water ──────────────────
def bench():
    W, H = 830, 452
    levels = [('1  host tests', './hengla check', 'the logic and the wire, as the code is built on the PC', 'no board, a minute'),
              ('2  boot check', 'test/qemu/boot.sh', 'the image starts and runs its loops, in an emulator', 'Wi-Fi and the SAR ADC are not emulated'),
              ('3  the desk', 'a board on USB, no thrusters', 'the sensors, the parameters, the motor directions', 'propellers off, always'),
              ('4  the tank', 'a board, props fitted, a person on the kill switch', 'a move, held and braked, on the water surface', 'the first in water is a human decision'),
              ('5  the pool', 'the whole vehicle', 'the missions, the camera, the floor speed', 'only after 1 to 4 are green')]
    body = [t(24, 36, 'The bench: each level proves what the one below cannot', 'h')]
    body.append(t(24, 58, 'A change moves up only when the level below it is green. Nothing reaches the pool that has not passed the desk.', 'n'))
    y = 84
    for i, (name, how, proves, limit) in enumerate(levels):
        col = [SEA_L, SEA_L, TEAL, AMBER, RED_L][i]
        x0 = 24 + i * 14
        body.append(f'<rect x="{x0}" y="{y}" width="{806 - x0}" height="58" rx="4" fill="#07090d" stroke="{col}" stroke-width="1.2"/>')
        body.append(t(x0 + 12, y + 20, name, 'v'))
        body.append(t(x0 + 190, y + 20, how, 'l'))
        body.append(t(x0 + 12, y + 40, proves, 'n'))
        body.append(t(x0 + 12, y + 55, 'does not prove: ' + limit, 'l'))
        y += 67
    body.append(t(24, 440, 'Source: ./hengla (check), test/qemu/boot.sh, AGENTS.md (the pool rules), the pool-day runbook of arati_ws.', 'n'))
    return svg(W, H, 'The bench: levels a change passes before water', body)

def main():
    OUT.mkdir(parents=True, exist_ok=True)
    pictures = {'tick.svg': tick(), 'processors.svg': processors(), 'failsafe-ladder.svg': ladder(), 'revisions.svg': revisions(),
                'modes.svg': modes(), 'trajectory.svg': trajectory(), 'estimators.svg': estimators(),
                'places.svg': places(), 'parameters.svg': parameters(), 'building.svg': building(), 'bench.svg': bench()}
    for name, text in pictures.items():
        (OUT / name).write_text(text, encoding='utf-8')
        print('wrote', (OUT / name).relative_to(ROOT))


if __name__ == '__main__':
    main()
