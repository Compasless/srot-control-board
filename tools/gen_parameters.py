#!/usr/bin/env python3
"""docs/parameter-table.md: every parameter the board has, from its own table, with the default it starts on and what it does.

    python3 tools/gen_parameters.py            writes the page
    python3 tools/gen_parameters.py --check    exits 1 when the page is old, or a parameter has nobody to say what it does

The names are read from src/comms/params.cpp and the defaults from include/config.h as the compiler sees it for the vehicle's own image, so they
cannot drift. What a parameter does is said here, once.
"""
import configparser
import re
import shlex
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PAGE = ROOT / 'docs/parameter-table.md'
IMAGE = 'esp32-icm-arati'          # the vehicle's; another image may start on other values (FRAME_CLASS, MOT_KEEP_TURN)
AXIS = {'RLL': 'roll', 'PIT': 'pitch', 'YAW': 'yaw'}

# (group, pattern, unit, what it does). `{a}` the axis, `{n}` the number. The first that matches counts.
SAYS = [
    ('Attitude', r'ATC_ANG_(RLL|PIT|YAW)_P', '1/s', 'Outer loop: how fast a turn is asked for each radian the {a} angle is off'),
    ('Attitude', r'ATC_RAT_(RLL|PIT|YAW)_P', 'torque per rad/s', 'Rate loop, proportional, {a}'),
    ('Attitude', r'ATC_RAT_(RLL|PIT|YAW)_I', 'torque per rad', 'Rate loop, integral, {a}: takes out what stands, as a propeller\'s torque'),
    ('Attitude', r'ATC_RAT_(RLL|PIT|YAW)_D', 'torque per rad/s2', 'Rate loop, derivative, {a}: brakes a swing, and lets noise through'),
    ('Attitude', r'ATC_RAT_(RLL|PIT|YAW)_FF', 'torque per rad/s', 'Torque given straight for the {a} rate that is asked for'),
    ('Attitude', r'ATC_RAT_(RLL|PIT|YAW)_IMAX', 'share of full torque', 'The most the {a} integral may give; 0 turns it off'),
    ('Attitude', r'ATC_RAT_(RLL|PIT|YAW)_FLTT', 'Hz', 'Low-pass on the {a} rate that is asked for'),
    ('Attitude', r'ATC_RAT_(RLL|PIT|YAW)_FLTD', 'Hz', 'Low-pass on the {a} derivative'),
    ('Attitude', r'ATC_RAT_(RLL|PIT|YAW)_SMAX', 'torque per s', 'How fast P and D together may change on {a}; past it they are turned down. 0 is off'),
    ('Attitude', r'ATC_RAT_(RLL|PIT|YAW)_PDMX', 'share of full torque', 'The most P and D together may give on {a}; 0 is no limit'),
    ('Attitude', r'ATC_ACC_([RPY])_MAX', 'deg/s2', 'How sharply the angle that is asked for may start and stop turning, {a}'),
    ('Attitude', r'ATC_DRAG_(RLL|PIT|YAW)', 'torque per (rad/s)2', 'Torque against the water\'s drag in a {a} turn'),
    ('Attitude', r'XC_FWD2YAW', 'torque per unit of thrust ahead', 'What the pusher turns the bow by, given to yaw the other way beforehand'),
    ('Attitude', r'XC_YAW2(RLL|PIT)', '-', 'How much of a yaw turn is given to {a} beforehand, since the hull leans in it'),
    ('Attitude', r'TRIM_EN', '0/1', 'Learns the torque that holds the hull level against a centre of buoyancy off the middle'),
    ('Attitude', r'TRIM_LEAK', '1/s', 'How fast that learnt torque is forgotten'),
    ('Attitude', r'TRIM_MAX', 'share of full torque', 'The most of it'),
    ('Attitude', r'ICM_BIAS_TAU', 's', 'How slowly the gyro\'s drift is learnt from the BNO085; 0 keeps the drift of the first still second'),
    ('Depth', r'DEPTH_([PID])', 'heave per m, m s, m/s', 'The one-loop depth controller, {n}; used when DEPTH_VEL_P is 0'),
    ('Depth', r'DEPTH_POS_P', '1/s', 'Cascade, outer: the vertical speed asked for each metre off'),
    ('Depth', r'DEPTH_VEL_([PI])', 'heave per m/s', 'Cascade, inner, {n}: heave for the vertical speed that is missing'),
    ('Depth', r'DEPTH_VEL_MAX', 'm/s', 'The fastest a held depth is gone back to'),
    ('Depth', r'DEPTH_FLTE', 'Hz', 'Low-pass on the depth error: takes out the barometer\'s single-sample steps of 4 cm'),
    ('Depth', r'DEPTH_SLEW', 'heave per s', 'How fast the heave output may change'),
    ('Depth', r'DEPTH_EST_W', 'rad/s', 'Bandwidth of the depth estimator that mixes the barometer with the accelerometer; 0 is the barometer alone'),
    ('Depth', r'DEPTH_SEAT_M', 'm', 'Going down through this depth, where the hull is just under, the depth loop begins on the trim it has learnt. 0 is off'),
    ('Depth', r'DEPTH_TRIM', 'heave', 'The heave it begins a hold with, for a hull that floats'),
    ('Depth', r'BARO_JIT_MAX', 'mbar', 'A barometer that jumps by more than this from sample to sample is not healthy, and every mode that holds depth is refused'),
    ('Depth', r'HEADROOM_DEPTH', 'm', 'How far under the surface a scripted manoeuvre stays'),
    ('Moves', r'MOVE_CRUISE_MAX', 'share of full thrust', 'The most thrust a move may ask for'),
    ('Moves', r'MOVE_ACCEL', 'per s', 'How fast a timed leg\'s thrust comes up'),
    ('Moves', r'MOVE_BRAKE_GAIN', '-', 'Thrust the other way at the end of a timed leg, as a share of the leg\'s own'),
    ('Moves', r'MOVE_BRAKE_K', 's', 'How long it brakes, for each share of thrust the leg had'),
    ('Moves', r'MOVE_DEPTH_RATE', 'm/s', 'How fast a dive goes'),
    ('Moves', r'MOVE_DEPTH_ACC', 'm/s2', 'How a dive slows into its depth'),
    ('Moves', r'MOVE_YAW_RATE', 'deg/s', 'How fast a turn goes when the move does not say'),
    ('Moves', r'MOVE_HOLD_XY', '0/1/2', 'Dives (1) and turns as well (2) keep their point over the floor by the bottom camera'),
    ('Moves', r'TURN_HOLD_I', '0/1', 'A turn keeps the yaw integral it had, instead of winding up against its own motion'),
    ('Moves', r'STUNT_RATE', 'deg/s', 'How fast a scripted roll or spin turns'),
    ('Moves', r'STUNT_SPIN_CNT', 'turns', 'How many turns a spin makes'),
    ('Sticks', r'PILOT_SPEED', 'share', 'The most the sticks may ask for'),
    ('Sticks', r'PILOT_YAW_RATE', 'deg/s', 'Turn rate at full stick'),
    ('Sticks', r'PILOT_EXPO', '0 to 1', 'Softer around the middle of the stick'),
    ('Sticks', r'JS_GAIN_DEFAULT', 'share', 'The gain the sticks start on; the buttons step it'),
    ('Sticks', r'BTN(\d+)_FUNCTION', 'code', 'What joystick button {n} does (the codes: PARAMETERS.md, Buttons)'),
    ('Sticks', r'LIGHTS_STEP', 'share', 'One press of the lights\' buttons'),
    ('Sticks', r'THR_TRIM_EN', '0/1', 'Learns the heave that holds the depth, so that the middle of the stick means stay'),
    ('Sticks', r'THR_TRIM_MAX', 'heave', 'The most of that'),
    ('Sticks', r'THR_TRIM_TAU', 's', 'How slowly it is learnt'),
    ('Thrusters', r'FRAME_CLASS', 'code', 'Which hull: 4 is Arati\'s seven thrusters. Read at power-on'),
    ('Thrusters', r'FRAME_CONFIG', 'code', 'Read by nothing today: kept so that old parameter files load'),
    ('Thrusters', r'FRAME_REVERSE', '0/1', 'Turns all six demands round. 0 on this hull'),
    ('Thrusters', r'MOT_(\d)_DIRECTION', '1 or -1', 'Which way thruster {n} pushes. Change one at a time, with the propellers clear'),
    ('Thrusters', r'MOT_PWM_TYPE', 'code', 'What the ESCs are spoken to with'),
    ('Thrusters', r'MOT_PWM_(MIN|MAX)', 'us', 'Pulse length at full astern and full ahead, for ESCs on PWM'),
    ('Thrusters', r'MOT_THST_EXPO', '0 to 1', 'Thrust grows with the square of the speed; this straightens it'),
    ('Thrusters', r'MOT_SPIN_MIN', 'share', 'The least a thruster is given once it is asked to push. 0: no floor'),
    ('Thrusters', r'MOT_SPIN_ARM', 'share', 'What every thruster turns at when armed and nothing is asked'),
    ('Thrusters', r'MOT_REV_HYST', 'share', 'A thruster changes its way round only when it is asked for more than this the other way'),
    ('Thrusters', r'MOT_KEEP_TURN', 'share', 'A pair keeps turning at this against each other, so that nothing stops and starts around zero'),
    ('Thrusters', r'MOT_BAT_V_(MIN|MAX)', 'V', 'Between these the output is raised as the pack falls; 0 is off'),
    ('Thrusters', r'ALLOC_PRIO', 'code', 'What gives way first when the thrusters cannot do everything'),
    ('Motor speed (Pico)', r'DSHOT_BIDIR', '0/1', 'The ESCs answer with their speed'),
    ('Motor speed (Pico)', r'RPM_LOOP', '0/1', 'The Pico holds each motor at its speed (1) or passes the throttle on (0)'),
    ('Motor speed (Pico)', r'RPM_K([PI])', '-', 'The speed loop, {n}'),
    ('Motor speed (Pico)', r'RPM_FF_A', '-', 'Throttle for a speed, before the loop corrects it'),
    ('Motor speed (Pico)', r'RPM_(IDLE|MIN_TGT|MAX)', 'rpm', 'The slowest a motor turns, the least the loop holds, and the speed of full thrust'),
    ('Motor speed (Pico)', r'RPM_FILT', '0 to 1', 'How much of each new speed reading is believed'),
    ('Motor speed (Pico)', r'RPM_SLEW', 'per step', 'How fast the throttle may change'),
    ('Failsafes', r'FS_GCS_ENABLE', '0/1', 'Surfaces when the companion says nothing for 5 s'),
    ('Failsafes', r'FS_GCS_(SYSID|COMPID)', 'MAVLink id', 'Whose heartbeat that is; 0 is anybody\'s'),
    ('Failsafes', r'FS_BAT_ENABLE', '0/1', 'Surfaces on a low thruster pack'),
    ('Failsafes', r'FS_BAT_VOLTAGE', 'V', 'Low is under this'),
    ('Failsafes', r'FS_DEPTH_MAX', 'm', 'Deeper than this for a second and it surfaces, in any mode'),
    ('Failsafes', r'FS_ESC_TEMP', 'deg C', 'An ESC hotter than this is said'),
    ('Failsafes', r'FS_ESC_TEMP_ACT', '0/1', 'And 1 also surfaces'),
    ('Failsafes', r'KILL_ESC_WIT', '0/1', 'When the power board\'s radio is lost under water, ESCs that answer are taken as proof that the power is on'),
    ('Failsafes', r'LEAK_EN', '0/1', 'Surfaces on water in the hull'),
    ('Failsafes', r'ARMING_CHECK', '0/1', 'Refuses to arm on an unhealthy sensor. Leave it on'),
    ('Failsafes', r'ESPNOW_EN', '0/1', 'Listens to the power board: kill switch, thruster pack, hull pressure'),
    ('Tuning', r'ATUNE', '0/1', 'Starts the autotune'),
    ('Tuning', r'ATUNE_AXES', 'bits', 'On which axes; chosen while disarmed'),
    ('Tuning', r'MTUNE_EN', '0/1', 'Lets the motors be tuned'),
    ('Tuning', r'ST_(ANGLE|RATE|DEPTH|RPM)_(MAX|DELTA)', 'deg, deg/s, m, rpm', 'A tune ends when the hull leans, spins, sinks or a motor runs past this'),
    ('Tuning', r'CTRL_TRACE', '0/1', 'Sends the control loops\' insides at 20 Hz'),
    ('Heading', r'MAG_YAW_REF', '0/1', 'Takes north from the magnetometer once at the start; the gyros carry it from there'),
    ('Heading', r'MAG_DECL', 'deg', 'From magnetic to true north, east positive'),
    ('Heading', r'MAG_ALIGN', '0/1', 'Set to 1: takes north again now, disarmed only'),
    ('Heading', r'MAG_FIELD_(MIN|MAX)', 'uT', 'A field outside these is iron nearby, and gives no north'),
    ('Power and signs', r'PM[12]_SRC', 'code', 'Where the voltage of the electronics (1) and thruster (2) pack comes from'),
    ('Power and signs', r'PM1_VMULT', 'V per V', 'The divider in front of the board\'s own voltage input'),
    ('Power and signs', r'PM2_VMULT', '-', 'Trims the volts the power board reports'),
    ('Power and signs', r'BUZZ_MASK', 'bits', 'Which events beep'),
    ('Power and signs', r'BUZZ_DUTY', '%', 'How loud'),
    ('Power and signs', r'THR_BEEP_EN', '0/1', 'The thrusters beep as well'),
    ('Power and signs', r'RGB_BRIGHTNESS', '0 to 255', 'The board\'s light'),
    ('Pins and outputs', r'PIN_(\w+)', 'GPIO', 'The ESP32 pin for {n}. Read at power-on'),
    ('Pins and outputs', r'SERVO(\d+)_(FUNCTION|MIN|MAX|TRIM|ROLE)', 'code, us', 'Output {n}: what drives it, its shortest, longest and resting pulse, and what it is allowed to be'),
    ('Calibration', r'CAL_(GYRO|ACC|MAG)_O[XYZ]', 'deg/s, m/s2, uT', 'What the sensor reads at rest, taken off. Written by the calibration, not by hand'),
    ('Calibration', r'CAL_(ACC|MAG)_S[XYZ]', '-', 'Its scale on that axis. Written by the calibration'),
    ('Calibration', r'CAL_BARO_Z', 'mbar', 'The pressure at the surface, from the last calibration of the depth'),
    ('Calibration', r'CAL_LVL_([RP])', 'deg', 'How the board sits in the hull, {a}'),
    ('Calibration', r'CAL_MDIR(\d)', '1 or -1', 'Which way thruster {n} was found to turn; MOT_{n}_DIRECTION goes on top of it'),
    ('Calibration', r'HULL_REF_KPA', 'kPa', 'The hull\'s pressure when it was closed: a leak shows against it. 0: not set'),
    ('Pins and outputs', r'SYS_PARAM_VER', '-', 'Read only: which set of defaults the board was filled from'),
]


def flags() -> list:
    """The -D flags of the vehicle's image, following `extends` and ${...} in platformio.ini."""
    ini = configparser.RawConfigParser(inline_comment_prefixes=(' ;',), comment_prefixes=(';', '#'), strict=False)
    ini.read(ROOT / 'platformio.ini')

    def value(env: str, key: str) -> str:
        while key not in ini['env:' + env]:
            env = ini['env:' + env]['extends'].removeprefix('env:')
        text = re.sub(r'\$\{this\.(\w+)\}', lambda m: value(env, m[1]), ini['env:' + env][key])
        return re.sub(r'\$\{env:([\w-]+)\.(\w+)\}', lambda m: value(m[1], m[2]), text)
    words = shlex.split(value(IMAGE, 'build_flags').replace('\n', ' '))
    return [w if w != '-D' else '-D' + words[i + 1] for i, w in enumerate(words) if w.startswith('-D')]


def defaults() -> dict:
    cpp = (ROOT / 'src/comms/params.cpp').read_text(encoding='utf-8')
    seen = subprocess.run(['g++', '-E', '-dM', '-x', 'c++', *flags(), '-I', str(ROOT / 'include'), '-I', str(ROOT / 'shared'), str(ROOT / 'include/config.h')],
                          capture_output=True, text=True, check=True).stdout
    named = {m[1]: m[2].strip() for m in re.finditer(r'^#define (\w+) (.+)$', seen, re.M)}
    ways = [w.strip() for w in named['DEF_MOT_DIRECTIONS'].strip('{} ').split(',')]

    def plain(text: str, deep: int = 0) -> str:
        t = re.sub(r'/\*.*?\*/|\((?:float|int)\)|(?<=[\d.])f\b', '', text.strip())
        if m := re.fullmatch(r'DEF_MOT_DIR\[(\d)\]', t):
            t = ways[int(m[1])]
        if deep < 6 and (more := re.sub(r'\b[A-Za-z_]\w+\b', lambda m: named.get(m[0], m[0]), t)) != t:
            return plain(more, deep + 1)
        if re.fullmatch(r'[\d.eE+\-*/() ]+', t):
            return f'{eval(t):.6g}'                     # arithmetic of the firmware's own numbers, nothing else gets here
        return t
    out = {m[1]: plain(m[2]) for m in re.finditer(r'\{\s*"(\w+)",\s*"\w+",\s*&g_params\.\w+(?:\[\d+\])?,\s*([^},]+)\}', cpp)}
    for i in range(1, 17):                              # built by name in buildTable()
        for part, was in (('ROLE', '1' if i <= 8 else '2'), ('FUNCTION', '0'), ('MIN', '1100'), ('MAX', '1900'), ('TRIM', '1500')):
            out[f'SERVO{i}_{part}'] = was
    for name in re.findall(r'"(CAL_\w+|HULL_REF_KPA)"', cpp):
        out[name] = '1' if re.search(r'_S[XYZ]$|MDIR', name) else '0'
    return out


def says(name: str):
    for group, pattern, unit, text in SAYS:
        if m := re.fullmatch(pattern, name):
            got = m[1] if m.groups() else ''
            axis = AXIS.get(got) or {'R': 'roll', 'P': 'pitch', 'Y': 'yaw'}.get(got, got)
            return group, unit, text.replace('{a}', axis).replace('{n}', got)
    return None


def page() -> tuple:
    rows, dumb = {}, []
    for name, value in defaults().items():
        got = says(name)
        if got:
            rows.setdefault(got[0], []).append((name, value, got[1], got[2]))
        else:
            dumb.append(name)
    groups = list(dict.fromkeys(g for g, *_ in SAYS))
    out = ['# Every parameter', '',
           f'{sum(map(len, rows.values()))} parameters, made from the board\'s own table by `tools/gen_parameters.py`: do not edit this page. A default here is what a board',
           'with an empty flash and the image of the vehicle (`esp32-icm-arati`) starts on. How a value is saved, and what can wipe it: [parameters.md](parameters.md). The longer story of the older ones, and',
           'the codes of the buttons: [PARAMETERS.md](../PARAMETERS.md).', '']
    for g in groups:
        if g not in rows:
            continue
        out += [f'## {g}', '', '| parameter | default | unit | what it does |', '|---|---|---|---|']
        told = set()
        for name, value, unit, text in rows[g]:
            many = re.sub(r'\d+', 'n', name) if re.match(r'(SERVO\d+|BTN\d+)_', name) else name
            if many in told:
                continue
            told.add(many)
            if many != name:
                these = [r for r in rows[g] if re.sub(r'\d+', 'n', r[0]) == many]
                value = ', '.join(dict.fromkeys(r[1] for r in these)) if len(set(r[1] for r in these)) < 4 else 'see PARAMETERS.md'
                text = re.sub(r'(button|Output) \d+', r'\1 n', text)
                name = many
            out.append(f'| `{name}` | {value} | {unit} | {text} |')
        out.append('')
    return '\n'.join(out), dumb


def main() -> int:
    text, dumb = page()
    if dumb:
        print('nobody says what these do (tools/gen_parameters.py, SAYS):', ', '.join(dumb))
        return 1
    if '--check' in sys.argv:
        if not PAGE.exists() or PAGE.read_text(encoding='utf-8') != text:
            print('docs/parameter-table.md is old: python3 tools/gen_parameters.py')
            return 1
        return 0
    PAGE.write_text(text, encoding='utf-8')
    print(f'{PAGE.relative_to(ROOT)}: {text.count(chr(10) + "| `")} rows')
    return 0


if __name__ == '__main__':
    sys.exit(main())
