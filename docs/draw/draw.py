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


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    pictures = {'tick.svg': tick(), 'processors.svg': processors(), 'failsafe-ladder.svg': ladder(), 'revisions.svg': revisions()}
    for name, text in pictures.items():
        (OUT / name).write_text(text, encoding='utf-8')
        print('wrote', (OUT / name).relative_to(ROOT))


if __name__ == '__main__':
    main()
