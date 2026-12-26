#!/usr/bin/env python3
"""The pictures of what the firmware does, drawn from runs of the firmware itself in a simulated pool.

    ARATI_SIM=/path/to/arati_sim python3 docs/draw/simulated.py [leg turn line place ladder]
    CHROME="google-chrome-stable" ARATI_WS=/path/to/arati_ws ... (optional: its fonts; the page falls back to system fonts)

It needs arati_sim checked out beside this repository, or named by ARATI_SIM: its tools/fly_fast.py and tools/fly_path.py run this
repository's firmware (the libboard.so that arati_sim builds from it) in arati_sim's pool. Nothing here is recorded in water. Each
picture says so in its small print. Every run is seeded; each picture draws one run, chosen by a rule the picture states.

Writes docs/media/<name>.webp (2x Chrome photographs of an SVG laid out here), about 1 to 2 minutes of CPU per picture on four jobs.
The blind picture (the same way with the bottom camera taken away) is drawn here too, for the arati_ws docs; this repository does not link it.
"""
import math
import multiprocessing
import os
import pathlib
import subprocess
import sys
import tempfile

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT = ROOT / 'docs' / 'media'
SIM = pathlib.Path(os.environ.get('ARATI_SIM', ROOT.parent / 'arati_sim')).resolve()
FONTS = pathlib.Path(os.environ.get('ARATI_WS', '')).joinpath('docs/assets/fonts') if os.environ.get('ARATI_WS') else None
CHROME = os.environ.get('CHROME', 'google-chrome-stable').split()
sys.path[:0] = [str(SIM), str(SIM / 'tools')]

from fly_fast import EYE, LENS, TURN, AHEAD, YAW, Swim, swell  # noqa: E402
import fly_path  # noqa: E402
from fly_path import Drawn, curve  # noqa: E402
from arati_sim.props import solid  # noqa: E402
from arati_sim.worlds import plan_of  # noqa: E402

INK, INK2, INK3, RULE, RED, SEA, AMBER, TEAL = '#e4e8ef', '#98a2b4', '#7b8598', '#1a2030', '#ff2a14', '#5a8dff', '#f88701', '#22d3c5'
A, R = .351, .0855                                    # half the hull's length and half its width, m (702 by 171 mm)
HERE = np.array([12., 0.])                            # where the simulated runs begin: the middle of the pool's far side


# ── the runs: the firmware, in the simulated pool ──────────────────────────
# The hull from the CAD (arati_sim/arati_sim/hull.py, 457 000 triangles), its silhouette in metres, simplified to sixty points.
# HULL_SIDE: forward and down, the origin at the hull's middle. HULL_TOP: forward and starboard. Length 0.70 m; 0.41 m across at the
# waist, 0.10 m at the bow; 0.17 m deep.
HULL_SIDE = [
    (-0.160, -0.085), (-0.127, -0.086), (-0.125, -0.072), (-0.123, -0.086), (+0.121, -0.086),
    (+0.122, -0.069), (+0.125, -0.068), (+0.127, -0.086), (+0.155, -0.086), (+0.161, -0.082),
    (+0.239, -0.072), (+0.269, -0.062), (+0.309, -0.064), (+0.349, -0.058), (+0.352, -0.055),
    (+0.352, +0.033), (+0.309, +0.042), (+0.265, +0.040), (+0.239, +0.050), (+0.211, +0.052),
    (+0.195, +0.058), (+0.173, +0.058), (+0.141, +0.066), (+0.126, +0.065), (+0.125, +0.046),
    (+0.122, +0.047), (+0.121, +0.066), (+0.116, +0.065), (+0.115, +0.050), (+0.091, +0.050),
    (+0.090, +0.055), (+0.104, +0.069), (+0.102, +0.077), (+0.093, +0.086), (-0.087, +0.086),
    (-0.094, +0.079), (-0.094, +0.071), (-0.084, +0.057), (-0.083, +0.050), (-0.119, +0.050),
    (-0.121, +0.066), (-0.124, +0.065), (-0.125, +0.050), (-0.127, +0.066), (-0.143, +0.066),
    (-0.159, +0.060), (-0.195, +0.058), (-0.211, +0.052), (-0.239, +0.050), (-0.265, +0.040),
    (-0.309, +0.042), (-0.345, +0.036), (-0.352, +0.033), (-0.351, -0.056), (-0.309, -0.064),
    (-0.269, -0.062), (-0.239, -0.072), (-0.161, -0.082), (-0.160, -0.085),
]
HULL_TOP = [
    (-0.068, -0.205), (+0.061, -0.206), (+0.078, -0.191), (+0.094, -0.157), (+0.114, -0.083),
    (+0.122, -0.077), (+0.123, +0.070), (+0.126, +0.069), (+0.127, -0.078), (+0.227, -0.066),
    (+0.235, -0.062), (+0.251, -0.062), (+0.257, -0.058), (+0.281, -0.058), (+0.349, -0.048),
    (+0.352, -0.045), (+0.352, +0.043), (+0.321, +0.050), (+0.283, +0.052), (+0.279, +0.056),
    (+0.255, +0.056), (+0.251, +0.060), (+0.231, +0.060), (+0.225, +0.064), (+0.159, +0.070),
    (+0.155, +0.074), (+0.117, +0.074), (+0.090, +0.167), (+0.076, +0.191), (+0.061, +0.204),
    (-0.069, +0.202), (-0.086, +0.185), (-0.096, +0.167), (-0.114, +0.109), (-0.121, +0.074),
    (-0.155, +0.074), (-0.159, +0.070), (-0.225, +0.064), (-0.243, +0.058), (-0.279, +0.056),
    (-0.283, +0.052), (-0.305, +0.052), (-0.351, +0.044), (-0.352, -0.045), (-0.347, -0.048),
    (-0.281, -0.058), (-0.257, -0.058), (-0.253, -0.062), (-0.235, -0.062), (-0.197, -0.070),
    (-0.147, -0.074), (-0.143, -0.078), (-0.127, -0.078), (-0.125, -0.062), (-0.124, -0.077),
    (-0.120, -0.079), (-0.114, -0.111), (-0.096, -0.169), (-0.088, -0.185), (-0.068, -0.205),
]


_clip = [0]


def _poly(points, x, y, k, sx=1., sy=1.):
    return ' '.join(f'{x + sx * a * k:.1f},{y + sy * b * k:.1f}' for a, b in points)


def hull_side(x, y, k, shade=RED, alpha=1.):
    """Arati from the side, bow to the right, from the CAD's own silhouette: x, y the middle in px, k px a metre.
    Red at both ends, a dark band across the middle (the hull's middle section)."""
    _clip[0] += 1
    cid = f'hs{_clip[0]}'
    poly = _poly(HULL_SIDE, x, y, k)
    band = f'<rect x="{x - .148 * k:.1f}" y="{y - .3 * k:.1f}" width="{.296 * k:.1f}" height="{.6 * k:.1f}" fill="#2b3447" stroke="#4a566e" stroke-width="1" clip-path="url(#{cid})"/>'
    return (f'<g opacity="{alpha:.2f}"><defs><clipPath id="{cid}"><polygon points="{poly}"/></clipPath></defs>'
            f'<polygon points="{poly}" fill="{shade}"/>{band}</g>')


def hull_top(x, y, k, heading_deg, shade=RED, alpha=1.):
    """Arati from above, from the CAD's own silhouette: x, y the middle in px, k px a metre; the bow is at heading_deg,
    clockwise from straight up (0 is up the page, 90 is to the right)."""
    _clip[0] += 1
    cid = f'ht{_clip[0]}'
    poly = _poly(HULL_TOP, 0, 0, k)
    band = f'<rect x="{-.148 * k:.1f}" y="{-.3 * k:.1f}" width="{.296 * k:.1f}" height="{.6 * k:.1f}" fill="#2b3447" stroke="#4a566e" stroke-width="1" clip-path="url(#{cid})"/>'
    return (f'<g transform="translate({x:.1f},{y:.1f}) rotate({heading_deg - 90:.2f})" opacity="{alpha:.2f}">'
            f'<defs><clipPath id="{cid}"><polygon points="{poly}"/></clipPath></defs>'
            f'<polygon points="{poly}" fill="{shade}"/>{band}<circle cx="{.33 * k:.1f}" cy="0" r="{max(1.5, .016 * k):.1f}" fill="{INK}"/></g>')


def frame_ahead_right(p, a, h):
    """Rows of a path as (ahead, right) from a, in the heading h (radians)."""
    rel = p[:, 1:3] - a
    fwd, rgt = np.array([math.cos(h), math.sin(h)]), np.array([-math.sin(h), math.cos(h)])
    return rel @ fwd, rel @ rgt


def leg_run(seed, metres=5., speed=.4):
    """A straight leg, as the board swims it: rows, where it began, and where it stopped against the mark."""
    rng = np.random.default_rng(seed)
    s = Swim(seed, [*swell(rng, 1.)])
    s.dive(1.2, HERE, 0.)
    s.run(1.)
    k0, t0 = len(s.rows), s.board.time
    a = s.board['hull.at'][:2].copy()
    h = math.radians(float(np.mean(s.path(-200)[:, 6])))
    said = s.move(10, metres, speed, 0, 30)
    s.run(1.)
    p = s.path(k0)
    on = float((p[-1, 1:3] - a) @ np.array([math.cos(h), math.sin(h)]))
    return dict(p=p, t0=t0, a=a, h=h, metres=metres, error_cm=100 * (on - metres), said=said)


def turn_run(seed, deg=90.):
    """A turn on the spot: the heading against time, turned so that a clockwise turn is positive."""
    s = Swim(seed, [])
    s.dive(1.2, HERE, 0.)
    s.run(1.)
    k0, t0 = len(s.rows), s.board.time
    said = s.move(YAW, deg, 0., seconds=20)
    s.run(3.)
    p = s.path(k0)
    turned = np.degrees(np.unwrap(np.radians(p[:, 6])))
    turned -= turned[0]
    turned *= 1. if turned[-1] >= 0 else -1.
    return dict(p=p, t0=t0, turned=turned, over=float(turned.max() - deg), said=said)


def way_points(seed, n=7):
    """n points, 1 to 2.2 m apart, each turning at most 60 degrees: one fixed way for every run of a picture."""
    rng = np.random.default_rng(seed)
    x, y, way, out = 0., 0., 0., []
    for _ in range(n):
        way = float(np.clip(way + math.radians(rng.uniform(-60, 60)), -1.2, 1.2))
        far = rng.uniform(1., 2.2)
        x, y = x + far * math.cos(way), y + far * math.sin(way)
        out.append((x, y, None, None))
    return out


def line_run(seed, points, speed=.4, learn=4, current=.03, blind_at=None, blind_for=10.):
    """A drawn way, swum as fly_path.swim swims it, with the rows kept: positions in the held heading's frame."""
    rng = np.random.default_rng(seed)
    to = rng.uniform(0, 2 * math.pi)
    f = Drawn(seed, [('hull.current', (current * math.cos(to), current * math.sin(to), 0))])
    f.dive(1., (8., 0.))
    for k in range(learn):
        f.move(10, (3., -3.)[k % 2], .4, 0, 20)
        f.move(10, (1.5, -1.5)[k % 2], .3, 1, 15)
    f.run(6)
    check = f.upload(points)
    b, k0, t0 = f.board, len(f.rows), f.board.time
    still = np.unwrap(np.radians([r[6] for r in f.rows[-500:]]))
    a, bow = b['hull.at'].copy(), float(still.mean())
    if blind_at is not None:                           # the bottom camera's flow is taken away for blind_for seconds
        due = [t0 + blind_at]

        def dark():
            if due and b.time >= due[0]:
                f.flow_due, due[:] = due[0] + blind_for, []
        run = f.run
        f.run = lambda seconds, each=None: run(seconds, lambda: dark() or (each() if each else False))
    said = f.move(fly_path.PATH, len(points), speed, 0, 200, check)
    f.run(.5)
    p = f.path(k0)
    c, s_ = math.cos(bow), math.sin(bow)
    n, e = p[:, 1] - a[0], p[:, 2] - a[1]
    swum = np.column_stack([c * n + s_ * e, c * e - s_ * n])
    heads = np.degrees(np.unwrap(np.radians(p[:, 6]))) - math.degrees(bow)
    drawn = curve(points, 0.)[:, :2]
    return dict(p=p, t0=t0, swum=swum, heads=heads, drawn=drawn, said=said, end=float(np.hypot(*(swum[-1] - drawn[-1]))),
                blind=(blind_at, blind_for) if blind_at is not None else None,
                scale=f.scale)


class Watch(Swim):
    """A flight whose cameras' sightings, and the board's own record of the place it keeps (TGT_REC), are kept."""

    def __init__(self, *a, **k):
        self.sights, self.records = [], []
        super().__init__(*a, **k)

    def as_camera(self, m):
        if m.get_type() == 'LANDING_TARGET':          # the flow messages come this way too
            self.sights.append((self.board.time, float(m.angle_x), float(m.distance), int(m.target_num)))
        super().as_camera(m)

    def hear(self, m):
        super().hear(m)
        if m.get_type() == 'DEBUG_FLOAT_ARRAY' and m.name.rstrip('\0') == 'TGT_REC':
            self.records.append((self.board.time, list(m.data)))


def flare_run(seed, stop=-.4, speed=.4):
    """The flare job of fly_fast, one run, with its sightings and the board's kept place of the flare (thing 7) watched."""
    rng = np.random.default_rng(1000 + seed)
    far, aside = rng.uniform(2.2, 5.), math.radians(rng.uniform(-24, 24))
    at = HERE + (far + LENS) * np.array([math.cos(aside), math.sin(aside)])
    plan = plan_of('sauvc', 1)
    plan['props'] = {'flare_red': {'kind': 'flare', 'at': [float(at[0]), float(at[1])], 'colour': [.6, .02, .02]}}
    s = Watch(seed, [*swell(rng, 1.)], {7: tuple(at)}, eye=dict(EYE), params=())
    solid(s.board, plan)
    s.dive(1.35, HERE, 0.)
    s.run(1.)
    t0, k0 = s.board.time, len(s.rows)
    said = s.move(11, stop, speed, TURN | AHEAD, 25, 7)
    s.run(1.)
    return dict(p=s.path(k0), t0=t0, at=at, said=said, sights=np.array(s.sights), records=s.records, all_rows=np.array(s.rows))


def ladder_run(seed, after=25.):
    """The computer goes silent: no heartbeat from the ground side from here on. Depth, armed and mode, every 0.1 s."""
    s = Swim(seed, [])
    s.dive(1.2, HERE, 0.)
    s.run(1.)
    s.next = math.inf                                  # no more heartbeats from us
    t0 = s.board.time
    rows = []
    while s.board.time - t0 < after:
        s.run(.1)
        rows.append((s.board.time - t0, float(s.board['hull.at'][2]), bool(s.armed), int(s.mode), float(s.board.attitude[2])))
    return dict(rows=np.array(rows), text=[(round(t - t0, 2), x) for t, x in s.text if t >= t0])


def job(args):
    kind, seed = args
    if kind == 'leg':
        return kind, seed, leg_run(seed)
    if kind == 'turn':
        return kind, seed, turn_run(seed)
    if kind == 'line':
        return kind, seed, line_run(seed, way_points(7, 7))
    if kind == 'blind':                                  # the same way, the bottom camera taken away from 8 s for 10 s
        return kind, seed, line_run(seed, way_points(7, 7), blind_at=8., blind_for=10.)
    if kind == 'flare':
        return kind, seed, flare_run(seed)
    return kind, seed, ladder_run(seed)


def runs_of(pool, kind, seeds):
    return {s: r for k, s, r in pool.map(job, [(kind, s) for s in seeds], 1)}


def median_by(runs, value):
    """The run whose value is the middle of the set: the one picture drawn from many runs."""
    return sorted(runs, key=lambda k: value(runs[k]))[len(runs) // 2]


# ── the drawing: palette, SVG, Chrome ──────────────────────────────────────
def text(x, y, s, cls='', anchor='start', extra=''):
    return f'<text x="{x:.1f}" y="{y:.1f}" class="{cls}" text-anchor="{anchor}" {extra}>{s}</text>'


def line(x1, y1, x2, y2, stroke, width=1., dash='', opacity=1.):
    d = f' stroke-dasharray="{dash}"' if dash else ''
    return f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{stroke}" stroke-width="{width}"{d} opacity="{opacity:.2f}"/>'


def polyline(points, stroke, width=1.5, opacity=1., dash=''):
    d = f' stroke-dasharray="{dash}"' if dash else ''
    pts = ' '.join(f'{x:.1f},{y:.1f}' for x, y in points)
    return f'<polyline points="{pts}" fill="none" stroke="{stroke}" stroke-width="{width}" stroke-linejoin="round" stroke-linecap="round" opacity="{opacity:.2f}"{d}/>'


def page(w, h, body, title):
    faces = ''
    if FONTS and FONTS.is_dir():
        faces = (f"@font-face{{font-family:M;src:url('file://{FONTS}/manrope-latin.woff2');font-weight:200 800}}"
                 f"@font-face{{font-family:Z;src:url('file://{FONTS}/zed-mono-extended.woff2')}}")
    style = (faces + f"text{{font-family:M,Manrope,Helvetica,Arial,sans-serif;fill:{INK}}}"
             f".n{{font-family:Z,'Zed Mono',ui-monospace,monospace;fill:{INK3};font-size:13px}}"
             f".s{{fill:{INK2};font-size:16px;font-weight:500}}.b{{font-size:24px;font-weight:700}}")
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" role="img" aria-label="{title}">'
           f'<style>{style}</style><rect width="{w}" height="{h}" fill="#000"/>' + ''.join(body) + '</svg>')
    return '<!doctype html><meta charset="utf-8"><body style="margin:0;background:#000">' + svg


def shoot(name, w, h, body, title):
    """Photograph the SVG at 2x with headless Chrome, in a folder under docs/draw that is removed afterwards."""
    from PIL import Image
    OUT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=ROOT / 'docs' / 'draw') as at:
        at = pathlib.Path(at)
        (at / 'p.html').write_text(page(w, h, body, title), encoding='utf-8')
        subprocess.run([*CHROME, '--headless=new', '--no-sandbox', '--allow-file-access-from-files', '--hide-scrollbars', '--force-device-scale-factor=2',
                        f'--window-size={w},{h}', f'--screenshot={at}/p.png', f'file://{at}/p.html'], check=True, capture_output=True)
        img = Image.open(at / 'p.png').convert('RGB')
        path = OUT / f'{name}.webp'
        img.save(path, quality=84, method=6)
    print(path.relative_to(ROOT), img.size, path.stat().st_size // 1000, 'kB', flush=True)


# ── the pictures ───────────────────────────────────────────────────────────
def leg_picture(runs):
    key = median_by(runs, lambda r: abs(r['error_cm']))
    r = runs[key]
    p, a, h = r['p'], r['a'], r['h']
    ahead, right = frame_ahead_right(p, a, h)
    t = p[:, 0] - r['t0']
    v = p[:, 7]                                        # the hull's own speed ahead, m/s, from the simulator
    W, H = 1100, 660
    k, x0, y0 = 150., 90., 230.
    X = lambda ah: x0 + ah * k
    body = [text(40, 58, 'A leg of 5 metres: it gathers speed, runs, brakes, then stands', 'b'),
            text(40, 86, f'Simulated: the real Hengla firmware in the simulated pool, not water. One of {len(runs)} legs: the one with the median error.', 's'),
            line(x0 - 30, y0 + 75, x0 + 6 * k, y0 + 75, RULE, 1.)]
    mark = x0 + r['metres'] * k
    body.append(line(mark, y0 - 90, mark, y0 + 110, AMBER, 1.5, '6 6'))
    body.append(text(mark, y0 - 98, f'asked: {r["metres"]:.2f} m', 'n', 'middle', f'style="fill:{AMBER}"'))
    err = r['error_cm']
    side = 'short of' if err < 0 else 'past'
    body.append(text(mark - 16, y0 + 118, f'stopped {abs(err):.1f} cm {side} the mark', 'n', 'end', f'style="fill:{INK}"'))
    strobes = [int(np.argmin(np.abs(t - s))) for s in np.arange(0, t[-1] + .01, 2.)]     # one hull every 2 s: 0.8 m at 0.4 m/s
    for n, i in enumerate(strobes):
        alpha = .18 + .82 * (n / max(1, len(strobes) - 1)) ** 1.5
        body.append(hull_top(X(ahead[i]), y0 + right[i] * k, k, 90., shade=RED, alpha=alpha if n < len(strobes) - 1 else 1.))
    body.append(text(X(-0.4), y0 + 100, 'from above, one hull every 2 s, the same clock as the speed below', 'n', 'start'))
    px0, py0, pw, ph = 90, 430, 960, 150
    vmax = max(.3, float(np.max(v)) * 1.15)
    vmin = min(-.05, float(np.min(v)) * 1.3)
    tx = lambda s: px0 + pw * s / t[-1]
    ty = lambda q: py0 + ph - ph * (q - vmin) / (vmax - vmin)
    body.append(line(px0, ty(0), px0 + pw, ty(0), INK3, .8, '3 3'))
    body.append(line(px0, py0 + ph, px0 + pw, py0 + ph, RULE, 1.))
    body.append(line(px0, py0, px0, py0 + ph, RULE, 1.))
    for q in np.arange(.2, vmax, .2):
        body.append(line(px0, ty(q), px0 + pw, ty(q), RULE, .8, '2 4'))
        body.append(text(px0 - 10, ty(q) + 4, f'{q:.1f}', 'n', 'end'))
    body.append(text(px0 - 10, py0 - 12, 'm/s', 'n', 'end'))
    for s in range(0, int(t[-1]) + 1):
        body.append(text(tx(s), py0 + ph + 22, f'{s} s', 'n', 'middle'))
    body.append(polyline([(tx(s), ty(q)) for s, q in zip(t, v)], SEA, 2.5))
    jm = int(np.argmin(v))
    if v[jm] < 0:                                       # the hull swims back at the end
        body.append(line(tx(t[jm]), ty(.13) + 8, tx(t[jm]), ty(v[jm]) - 4, AMBER, 1, '', .8))
        body.append(text(tx(t[jm]) + 14, ty(.13), 'overshoots, comes back', 'n', 'middle', f'style="fill:{AMBER}"'))
    for i in strobes:
        body.append(line(tx(t[i]), py0 + ph - 6, tx(t[i]), py0 + ph + 2, INK2, 1.))
    pk = int(np.argmax(v))
    start_run = int(np.argmax(v > .9 * v[pk]))
    after = np.where((t > t[pk]) & (v < .05))[0]
    end = int(after[0]) if len(after) else len(t) - 1
    body.append(text(tx(t[start_run] / 2), py0 - 12, 'gathers speed', 'n', 'middle'))
    body.append(text(tx((t[start_run] + t[pk]) / 2 + .1), py0 - 12, 'runs', 'n', 'middle'))
    body.append(text(tx((t[pk] + t[end]) / 2), py0 - 12, 'brakes', 'n', 'middle'))
    body.append(text(tx(t[end] + .5 * (t[-1] - t[end])), py0 - 12, 'stands', 'n', 'middle'))
    errs = [abs(runs[q]['error_cm']) for q in runs]
    body.append(text(40, 626, f'Simulator truth, 100 rows a second. The board answered REACHED. Set of {len(runs)}: mean {np.mean(errs):.1f} cm off the mark, '
                             f'worst {max(errs):.1f} cm.', 'n'))
    return W, H, body


def turn_picture(runs):
    key = median_by(runs, lambda r: r['over'])
    r = runs[key]
    turned, t = r['turned'], r['p'][:, 0] - r['t0']
    W, H = 1100, 660
    k, cx, cy = 230., 250., 340.
    overs = [runs[q]['over'] for q in runs]
    body = [text(40, 58, 'A turn of 90 degrees overshoots by about two degrees, then settles', 'b'),
            text(40, 86, f'Simulated: the real Hengla firmware in the simulated pool, not water. One of {len(runs)} turns: the one with the median overshoot.', 's')]
    strobes = [int(np.argmin(np.abs(t - s))) for s in np.arange(0, t[-1] + .01, 1.)]
    for n, i in enumerate(strobes):
        body.append(hull_top(cx, cy, k, turned[i], shade=RED, alpha=.15 + .85 * (n / max(1, len(strobes) - 1)) ** 1.5))
    body.append(text(40, cy + .75 * k, 'from above, one hull every 1 s, the same clock as the heading', 'n', 'start'))
    px0, py0, pw, ph = 600, 150, 440, 300
    vmax = max(90. * 1.1, float(np.max(turned)) * 1.05)
    tx = lambda s: px0 + pw * s / t[-1]
    ty = lambda q: py0 + ph - ph * q / vmax
    body.append(line(px0, py0 + ph, px0 + pw, py0 + ph, RULE, 1.))
    body.append(line(px0, py0, px0, py0 + ph, RULE, 1.))
    for q in range(0, int(vmax) + 1, 30):
        body.append(line(px0, ty(q), px0 + pw, ty(q), RULE, .8, '2 4'))
        body.append(text(px0 - 10, ty(q) + 4, f'{q}', 'n', 'end'))
    body.append(text(px0 - 10, py0 - 12, 'deg', 'n', 'end'))
    body.append(line(px0, ty(90.), px0 + pw, ty(90.), TEAL, 1.2, '6 5'))
    body.append(text(px0 + 8, ty(90.) - 8, 'asked: 90', 'n', 'start', f'style="fill:{TEAL}"'))
    body.append(polyline([(tx(s), ty(q)) for s, q in zip(t, turned)], SEA, 2.5))
    pk = int(np.argmax(turned))
    body.append(line(tx(t[pk]), ty(turned[pk]), tx(t[pk]), ty(90.), AMBER, 1.2))
    body.append(text(tx(t[pk]) - 10, ty(turned[pk]) - 16, f'overshoot {r["over"]:+.1f} deg', 'n', 'end', f'style="fill:{AMBER}"'))
    for s in range(0, int(t[-1]) + 1, 2):
        body.append(text(tx(s), py0 + ph + 22, f'{s} s', 'n', 'middle'))
    body.append(text(40, 626, f'Simulator truth, 100 rows a second. The whole set of {len(runs)} turns overshoots by {min(overs):.1f} to '
                             f'{max(overs):.1f} deg (median {np.median(overs):.1f}).', 'n'))
    return W, H, body


def line_picture(runs):
    key = median_by(runs, lambda r: float(np.mean([np.min(np.hypot(*(r['drawn'] - s).T)) for s in r['swum'][::5]])))
    r = runs[key]
    drawn, swum, heads = r['drawn'], r['swum'], r['heads']
    pts = np.array([(q[0], q[1]) for q in way_points(7, 7)])
    allp = np.vstack([drawn, swum, pts, [[0, 0]]])
    lo, hi = allp.min(0), allp.max(0)
    # the way lies across the page: ahead is to the right, the right side of the hull is down the page
    k = min(1000. / max(1e-6, hi[0] - lo[0]), 430. / max(1e-6, hi[1] - lo[1]))
    x0, y0 = 60 - lo[0] * k, 150 - lo[1] * k
    S = lambda ah, rt: (x0 + ah * k, y0 + rt * k)
    W, H = 1100, 660
    body = [text(40, 58, 'A drawn way: the board makes one smooth curve through the points, and the hull swims it', 'b'),
            text(40, 86, 'Simulated: the real Hengla firmware in the simulated pool, not water. Ahead to the right; the hull held its heading.', 's'),
            text(40, 118, 'numbered: the points drawn', 'n', 'start', f'style="fill:{INK}"'),
            text(300, 118, 'blue: the curve the board makes', 'n', 'start', f'style="fill:{SEA}"'),
            text(620, 118, 'white, with hulls: where the hull went', 'n', 'start', f'style="fill:{INK}"'),
            polyline([S(a, b) for a, b in drawn], SEA, 2.5), polyline([S(a, b) for a, b in swum], INK, 1.4, .85)]
    for n in range(0, len(swum), 200):
        ah, rt = swum[n]
        body.append(hull_top(*S(ah, rt), k, 90. + heads[n], shade=RED, alpha=.9))
    for n, (a, b) in enumerate(pts, 1):
        cx_, cy_ = S(a, b)
        body.append(f'<circle cx="{cx_:.1f}" cy="{cy_:.1f}" r="5" fill="#000" stroke="{INK}" stroke-width="2"/>')
        body.append(text(cx_ + 6, cy_ - 9, str(n), 'n', 'start', f'style="fill:{INK}"'))
    off = np.array([np.min(np.hypot(*(drawn - s).T)) for s in swum[::5]]) * 100
    body.append(text(40, 628, f'Simulator truth at 100 rows a second. This run: {off.mean():.0f} cm off the curve on average, {off.max():.0f} cm at worst. '
                             'Firmware revision 33.', 'n'))
    return W, H, body


def flare_in_frame(r):
    """The flare's place in the frame of the run's start: ahead and right, m."""
    fl = frame_ahead_right(np.array([[0, *r['at']]]), r['p'][0, 1:3], math.radians(r['p'][0, 6]))
    return np.array([float(fl[0][0]), float(fl[1][0])])


def place_picture(runs):
    def final(r):
        return float(np.hypot(*(np.array(kept_places(r)[-1][1:3]) - flare_in_frame(r))))
    key = median_by(runs, lambda r: abs(final(r)))
    r = runs[key]
    p, a, h0 = r['p'], r['p'][0, 1:3], math.radians(r['p'][0, 6])
    ahead, right = frame_ahead_right(p, a, h0)
    flare = flare_in_frame(r)
    t = p[:, 0] - r['t0']
    rows = r['all_rows']
    W, H = 1100, 660
    k = 200.
    S = lambda ah, rt: (110 + ah * k, 245 + rt * k)
    body = [text(40, 58, 'A seen thing: each sighting narrows the place the board keeps, until the hull is on it', 'b'),
            text(40, 86, 'Simulated: the real Hengla firmware in the simulated pool, not water. One run of the flare job, from above.', 's')]
    body.append(polyline([S(x, y) for x, y in zip(ahead, right)], INK2, 1.2, .7))
    for i in range(0, len(p), 200):
        body.append(hull_top(*S(ahead[i], right[i]), k, 90. + p[i, 6] - math.degrees(h0), shade=RED, alpha=.2 + .55 * i / len(p)))
    fx, fy = S(*flare)
    body.append(f'<circle cx="{fx:.1f}" cy="{fy:.1f}" r="{.04 * k:.1f}" fill="{RED}" stroke="{INK}" stroke-width="1.5"/>')
    body.append(text(fx, fy + 44, 'the flare', 'n', 'middle', f'style="fill:{INK}"'))
    sights = np.asarray(r['sights'])
    step = max(1, len(sights) // 12)
    for tt, brg, dist, _ in sights[::step]:
        i = int(np.argmin(np.abs(rows[:, 0] - tt)))
        hh = math.radians(rows[i, 6])
        cam = rows[i, 1:3] + .335 * np.array([math.cos(hh), math.sin(hh)])
        th = hh + brg
        seen = cam + dist * np.array([math.cos(th), math.sin(th)])
        c = frame_ahead_right(np.array([[0, *cam]]), a, h0)
        sp = frame_ahead_right(np.array([[0, *seen]]), a, h0)
        c, sp = (float(c[0][0]), float(c[1][0])), (float(sp[0][0]), float(sp[1][0]))
        body.append(line(*S(*c), *S(*sp), SEA, .9, '', .5))
        body.append(line(*S(*sp), fx, fy, INK3, .8, '2 3', .6))          # the sighting's error: from where it put the flare to the flare
        body.append(f'<circle cx="{S(*sp)[0]:.1f}" cy="{S(*sp)[1]:.1f}" r="2.4" fill="{SEA}" opacity=".85"/>')
    kept = kept_places(r)
    after = [q for q in kept if q[0] >= 0]
    pick = [after[int(i)] for i in np.linspace(0, len(after) - 1, 4).round()]
    for tt, ah_, rt_, sa_, sl_ in pick:
        cx_, cy_ = S(ah_, rt_)
        i = int(np.argmin(np.abs(t - tt)))
        ang = math.degrees(math.atan2(rt_ - right[i], ah_ - ahead[i]))
        body.append(f'<ellipse cx="{cx_:.1f}" cy="{cy_:.1f}" rx="{max(1.2, sl_ * k):.1f}" ry="{max(1.2, sa_ * k):.1f}" fill="none" stroke="{AMBER}" stroke-width="1.5" '
                    f'transform="rotate({ang:.1f} {cx_:.1f} {cy_:.1f})"/>')
        body.append(f'<circle cx="{cx_:.1f}" cy="{cy_:.1f}" r="2" fill="{AMBER}"/>')
    zx, zy, zk = 800, 225, 1000.
    body.append(f'<rect x="{zx - 130}" y="{zy - 95}" width="260" height="190" fill="none" stroke="{RULE}"/>')
    body.append(f'<rect x="{fx - .14 * k:.1f}" y="{fy - .14 * k:.1f}" width="{.28 * k:.1f}" height="{.28 * k:.1f}" fill="none" stroke="{INK3}" stroke-dasharray="3 3"/>')
    body.append(text(zx - 130, zy - 104, 'the flare, zoomed: 1 m = 1000 px', 'n', 'start'))
    zoomed = [q for q in kept if abs(q[1] - flare[0]) < .13 and abs(q[2] - flare[1]) < .09]
    for q in zoomed[::max(1, len(zoomed) // 14)]:
        body.append(f'<circle cx="{zx + (q[1] - flare[0]) * zk:.1f}" cy="{zy + (q[2] - flare[1]) * zk:.1f}" r="2" fill="{AMBER}" opacity=".75"/>')
    body.append(f'<circle cx="{zx:.1f}" cy="{zy:.1f}" r="5" fill="{RED}"/>')
    body.append(text(zx + 10, zy + 80, 'the flare', 'n', 'start', f'style="fill:{INK}"'))
    body.append(text(60, 150, 'the hull, to scale, every 2 s', 'n', 'start', f'style="fill:{INK2}"'))
    body.append(text(60, 170, 'a sighting: a ray from the camera to where it put the thing', 'n', 'start', f'style="fill:{SEA}"'))
    body.append(text(60, 190, 'the board\'s kept place: 1 sigma, true size, at ' + ', '.join(f'{q[0]:.1f}' for q in pick) + ' s', 'n', 'start', f'style="fill:{AMBER}"'))
    px0, py0, pw, ph = 90, 500, 960, 80
    tk = np.array([q[0] for q in kept])
    ek = np.array([np.hypot(q[1] - flare[0], q[2] - flare[1]) for q in kept]) * 100
    sk = np.array([q[3] for q in kept]) * 100
    slk = np.array([q[4] for q in kept]) * 100
    ymax = float(max(10., np.nanmax(ek) * 1.1))
    tx = lambda s: px0 + pw * s / max(t[-1], 1e-6)
    ty = lambda q: py0 + ph - ph * q / ymax
    body.append(line(px0, py0 + ph, px0 + pw, py0 + ph, RULE))
    body.append(line(px0, py0, px0, py0 + ph, RULE))
    for q in range(0, int(ymax) + 1, 20):
        body.append(text(px0 - 10, ty(q) + 4, f'{q}', 'n', 'end'))
    body.append(text(px0 - 10, py0 - 6, 'cm', 'n', 'end'))
    body.append(polyline([(tx(x), ty(y)) for x, y in zip(tk, ek)], INK, 1.8))
    body.append(polyline([(tx(x), ty(y)) for x, y in zip(tk, slk)], AMBER, 1.8))
    body.append(polyline([(tx(x), ty(y)) for x, y in zip(tk, sk)], SEA, 1.8))
    body.append(text(px0, py0 - 14, 'white: the error of the kept place', 'n', 'start', f'style="fill:{INK}"'))
    body.append(text(px0 + 300, py0 - 14, 'amber: sigma along the sight line', 'n', 'start', f'style="fill:{AMBER}"'))
    body.append(text(px0 + 620, py0 - 14, 'blue: sigma across it', 'n', 'start', f'style="fill:{SEA}"'))
    for s_ in range(0, int(t[-1]) + 1, 2):
        body.append(text(tx(s_), py0 + ph + 20, f'{s_} s', 'n', 'middle'))
    body.append(text(40, 636, f'Simulator truth. The kept place: the board\'s TGT_REC, {len(kept)} reports. Error {ek[0]:.0f} cm at first, {ek[-1]:.1f} cm at the last. '
                             f'Run {key} of {len(runs)}, the median by its final error.', 'n'))
    return W, H, body


def kept_places(r):
    """The board's kept place of the flare (slot 7 of TGT_REC), as (time from the move's start, ahead, right, sigma across, sigma along) in the start's frame."""
    a, h0 = r['p'][0, 1:3], math.radians(r['p'][0, 6])
    rows = r['all_rows']
    out = []
    for tr, data in r['records']:
        for jj in range(3, len(data) - 7, 8):
            if int(round(data[jj])) != 7:
                continue
            i = int(np.argmin(np.abs(rows[:, 0] - tr)))
            hh = math.radians(rows[i, 6])
            world = rows[i, 1:3] + data[jj + 1] * np.array([math.cos(hh), math.sin(hh)]) + data[jj + 2] * np.array([-math.sin(hh), math.cos(hh)])
            ff = frame_ahead_right(np.array([[0, *world]]), a, h0)
            out.append((tr - r['t0'], float(ff[0][0]), float(ff[1][0]), data[jj + 3], data[jj + 4]))
    return out


def ladder_picture(runs):
    key = sorted(runs)[0]
    r = runs[key]
    rows = r['rows']
    tt, dep = rows[:, 0], rows[:, 1]
    W, H = 1100, 660
    T = 25.
    x0, x1 = 110, 1040
    X = lambda s_: x0 + (x1 - x0) * s_ / T
    kd = 200.
    Y = lambda d: 200 + kd * d
    surfs = [next((s_ for s_, m_ in runs[q]['text'] if 'surfaced' in m_), None) for q in sorted(runs)]
    surf = surfs[0]
    body = [text(40, 58, 'Silent computer: the board rises at 5 s and disarms at the surface', 'b'),
            text(40, 86, 'Simulated: the real firmware, not water. The computer\'s heartbeat stops at 0 s; nothing else changes.', 's'),
            line(x0, Y(0), x1, Y(0), SEA, 1.2), text(34, Y(0) - 8, 'surface', 'n', 'start', f'style="fill:{SEA}"')]
    for d in (.5, 1.0, 1.5):
        body.append(line(x0, Y(d), x1, Y(d), RULE, .8, '2 4'))
        body.append(text(34, Y(d) + 4, f'{d:.1f} m', 'n', 'start'))
    base = Y(1.6)
    body.append(line(x0, base, x1, base, INK3, 1))
    for s_ in range(0, int(T) + 1, 5):
        body.append(line(X(s_), base, X(s_), base + 7, INK3, 1))
        body.append(text(X(s_), base + 22, f'{s_} s', 'n', 'middle'))
    m = tt <= T
    body.append(polyline([(X(a), Y(b)) for a, b in zip(tt[m], dep[m])], INK, 2.2))
    body.append(f'<rect x="{X(0):.1f}" y="128" width="{X(5) - X(0):.1f}" height="14" fill="{INK3}" opacity=".7"/>')
    body.append(text(X(0), 118, 'no heartbeat from the computer: 5 s', 'n', 'start', f'style="fill:{INK}"'))
    body.append(line(X(5), 124, X(5), Y(1.6), AMBER, 1, '4 4', .8))
    body.append(text(X(5) + 8, 156, 'at 5.0 s the board says: "Failsafe: surfacing"', 'n', 'start', f'style="fill:{AMBER}"'))
    for ts, shade, alpha in ((0.0, RED, 1.), (5.0, RED, .8), (14.0, RED, .5), (surf, AMBER, 1.)):
        i = int(np.argmin(np.abs(tt - ts)))
        d = float(dep[i])
        body.append(line(X(ts), Y(0), X(ts), Y(d) - 22, SEA, 1, '2 4', .5))
        body.append(hull_side(X(ts), Y(d), 230., shade=shade, alpha=alpha))
        body.append(text(X(ts), Y(d) - 30, f'{ts:.1f} s', 'n', 'middle', f'style="fill:{INK}"'))
    body.append(text(X(0) + 8, Y(1.2) + 46, 'still working: holding 1.2 m', 'n', 'start', f'style="fill:{INK2}"'))
    body.append(text(X(14) + 90, Y(.5) + 4, 'rising: the trace', 'n', 'start', f'style="fill:{INK2}"'))
    body.append(text(X(15.5), Y(0.) - 14, f'surfaced, disarmed at {surf:.1f} s', 'n', 'start', f'style="fill:{AMBER}"'))
    body.append(text(40, 628, f'Simulator truth at 100 rows a second. The board\'s own words: "surfaced - disarmed" at '
                             f'{" and ".join(f"{x:.1f}" for x in surfs if x is not None)} s, in {len(surfs)} runs.', 'n'))
    return W, H, body


def blind_picture(runs):
    ks = sorted(runs)
    r0 = runs[ks[0]]
    drawn = r0['drawn']
    b0, b1 = r0['blind']
    W, H = 1100, 680
    raw_ends = np.array([runs[q]['swum'][-1] for q in ks])
    # the camera's metre: the sim draws it a few per cent out (f.scale, 1 sigma 2 %). The board stops when its own distance reaches the
    # drawn one, so each track is the drawn way divided by f.scale; multiplying by f.scale takes the metre out
    fixed = {q: runs[q]['swum'] * runs[q]['scale'] for q in ks}
    fix_ends = np.array([fixed[q][-1] for q in ks])
    off_raw = np.hypot(*(raw_ends - drawn[-1]).T) * 100
    off_fix = np.hypot(*(fix_ends - drawn[-1]).T) * 100
    def widest(e):
        return max(np.hypot(*(a - b)) for i, a in enumerate(e) for b in e[i + 1:]) * 100
    allp = np.vstack([drawn] + [runs[q]['swum'] for q in ks])
    lo, hi = allp.min(0), allp.max(0)
    k = min(1000. / max(1e-6, hi[0] - lo[0]), 400. / max(1e-6, hi[1] - lo[1]))
    x0, y0 = 60 - lo[0] * k, 150 - lo[1] * k
    S = lambda ah, rt: (x0 + ah * k, y0 + rt * k)
    body = [text(40, 58, 'Ten seconds without the bottom camera: twelve runs of one way, and where each ends', 'b'),
            text(40, 86, f'Simulated: firmware revision 33 in the simulated pool, not water. Camera off from {b0:.0f} s to {b0 + b1:.0f} s (amber). Same way, twelve runs.', 's'),
            text(40, 118, 'twelve tracks; amber while the camera is off; ahead to the right', 'n', 'start', f'style="fill:{INK2}"'),
            polyline([S(a, b) for a, b in drawn], INK2, 1.8, .9, '4 6')]
    for q in ks:
        sw, p, t0 = runs[q]['swum'], runs[q]['p'], runs[q]['t0']
        dark = ((p[:, 0] - t0) >= b0) & ((p[:, 0] - t0) <= b0 + b1)
        body.append(polyline([S(a, b) for a, b in sw], INK, 1.6, .5))
        seg = [S(a, b) for (a, b), d in zip(sw, dark) if d]
        if len(seg) > 1:
            body.append(polyline(seg, AMBER, 3.2, .95))
    # the ends, in a zoom with cross-hairs on the drawn end: raw (white) and with the metre divided out (teal)
    zx, zy, zk = 880, 455, 300.
    dx, dy = drawn[-1]
    Z = lambda ah, rt: (zx + (rt - dy) * zk, zy - (ah - dx) * zk)
    body.append(f'<rect x="{zx - 150}" y="{zy - 110}" width="300" height="220" fill="#000" stroke="{RULE}"/>')
    body.append(line(zx - 150, zy, zx + 150, zy, INK3, .8, '3 3'))
    body.append(line(zx, zy - 110, zx, zy + 110, INK3, .8, '3 3'))
    body.append(f'<circle cx="{zx:.1f}" cy="{zy:.1f}" r="4" fill="{INK}"/>')
    for e in raw_ends:
        cx_, cy_ = Z(e[0], e[1])
        body.append(f'<circle cx="{cx_:.1f}" cy="{cy_:.1f}" r="4" fill="{AMBER}" opacity=".95"/>')
    for e in fix_ends:
        cx_, cy_ = Z(e[0], e[1])
        body.append(f'<circle cx="{cx_:.1f}" cy="{cy_:.1f}" r="3" fill="{TEAL}"/>')
    body.append(line(zx - 130, zy + 96, zx - 130 + .10 * zk, zy + 96, INK, 3))
    body.append(text(zx - 130, zy + 84, '10 cm, to scale', 'n', 'start', f'style="fill:{INK}"'))
    body.append(text(zx - 150, zy + 152, 'the ends from the drawn end, 1 m = 300 px', 'n', 'start'))
    body.append(text(zx - 150, zy + 168, 'amber: as swum; teal: the metre taken out', 'n', 'start', f'style="fill:{INK2}"'))
    body.append(text(40, 636, 'The camera\'s metre is up to a few per cent out, as before a pool is taped (simulated: 1 sigma 2 %).', 'n', 'start', f'style="fill:{INK}"'))
    body.append(text(40, 656, f'Ends from the drawn end, median / worst: as swum {np.median(off_raw):.0f} / {off_raw.max():.0f} cm, widest pair {widest(raw_ends):.0f} cm; '
                             f'metre taken out {np.median(off_fix):.1f} / {off_fix.max():.0f} cm, widest pair {widest(fix_ends):.0f} cm.', 'n'))
    return W, H, body, dict(raw_median=float(np.median(off_raw)), raw_worst=float(off_raw.max()), fix_median=float(np.median(off_fix)),
                            fix_worst=float(off_fix.max()), raw_widest=float(widest(raw_ends)), fix_widest=float(widest(fix_ends)),
                            scales=[round(float(runs[q]['scale']), 4) for q in ks])


# ── main ───────────────────────────────────────────────────────────────────
PICTURES = {
    'leg': ('leg', 'A leg of 5 metres', lambda P: leg_picture(P['leg'])),
    'turn': ('turn', 'A turn of 90 degrees', lambda P: turn_picture(P['turn'])),
    'line': ('line', 'A drawn way', lambda P: line_picture(P['line'])),
    'place': ('place', 'A seen thing', lambda P: place_picture(P['flare'])),
    'ladder': ('ladder', 'When the computer goes silent', lambda P: ladder_picture(P['ladder'])),
    'blind': ('blind', 'Ten seconds without the bottom camera', lambda P: blind_picture(P['blind'])),
}
NEEDS = {'leg': ('leg', range(1, 13)), 'turn': ('turn', range(1, 13)), 'line': ('line', range(1, 5)),
         'place': ('flare', range(1, 9)), 'ladder': ('ladder', range(1, 3)), 'blind': ('blind', range(1, 13))}


def main(names):
    if not SIM.is_dir():
        raise SystemExit(f'arati_sim not found at {SIM}: set ARATI_SIM to its folder')
    with multiprocessing.get_context('spawn').Pool(4) as pool:
        P = {}
        for name in names:
            kind, seeds = NEEDS[name]
            if kind not in P:
                P[kind] = runs_of(pool, kind, seeds)
                print(f'{kind}: {len(P[kind])} runs', flush=True)
            file, title, make = PICTURES[name]
            made = make(P)
            w, h, body = made[:3]
            if len(made) > 3:
                print(name, made[3], flush=True)
            shoot(file, w, h, body, title)


if __name__ == '__main__':
    chosen = sys.argv[1:] or list(PICTURES)
    unknown = [n for n in chosen if n not in PICTURES]
    if unknown:
        raise SystemExit(f'unknown picture {unknown}: {" ".join(PICTURES)}')
    main(chosen)
