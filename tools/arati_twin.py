#!/usr/bin/env python3
"""Which Arati this firmware has to fly with.

Hengla and Arati are one vehicle in two repositories. A change to what they share, a mode
number or a message, needs a pull request on each side, and each side's checks would wait for
the other for ever. So a firmware pull request names its twin on a line of its own:

    Arati: Compasless/arati_ws#123

and is tested against that branch. The firmware side merges first, then Arati's moves its
FIRMWARE_PIN to the merged commit. Until it does, main here already needs the twin, so every
other firmware pull request is tested against it too, without having to say so.

A twin is a branch of arati_ws itself. A pull request from a fork is refused: its code would run
in this repository's checks, on main as well, and anyone can open one.

    PR_BODY=... python3 tools/arati_twin.py     # prints a git ref of arati_ws
"""
import json
import os
import re
import subprocess
import sys

HENGLA, ARATI = 'Compasless/srot-control-board', 'Compasless/arati_ws'
TWIN = re.compile(r'^[ \t]*Arati:[ \t]*(?:https://github\.com/)?(?:Compasless/arati_ws(?:#|/pull/)|#)(\d{1,6})[ \t]*\r?$', re.M)


def named(body):
    """The twin a pull request's text names, or None. Two different ones is a mistake."""
    found = set(TWIN.findall(body or ''))
    if len(found) > 1:
        raise SystemExit(f'two different Arati twins are named: {sorted(found)}')
    return int(found.pop()) if found else None


def choose(body, twin_state, merged_bodies):
    """(ref, reason). `twin_state(n)` is OPEN, MERGED, CLOSED or FORK (open, from someone else's
    copy); `merged_bodies` is the text of the firmware pull requests merged lately, newest first."""
    n = named(body)
    if n is not None:
        state = twin_state(n)
        if state == 'CLOSED':
            raise SystemExit(f'the named twin, {ARATI}#{n}, was closed without merging')
        if state == 'FORK':
            raise SystemExit(f'{ARATI}#{n} comes from a fork: a twin has to be a branch of {ARATI}')
        if state == 'OPEN':
            return f'refs/pull/{n}/head', f'the twin this change names, {ARATI}#{n}'
        return 'refs/heads/main', f'the named twin, {ARATI}#{n}, is merged'
    for old in merged_bodies:
        m = named(old)
        if m is not None and twin_state(m) == 'OPEN':
            return f'refs/pull/{m}/head', f'main already needs {ARATI}#{m}, which is not merged yet'
    return 'refs/heads/main', "Arati's main"


def gh(*args):
    return json.loads(subprocess.run(['gh', *args], check=True, capture_output=True, text=True).stdout)


def state(n):
    pr = gh('pr', 'view', str(n), '-R', ARATI, '--json', 'state,isCrossRepository')
    return 'FORK' if pr['state'] == 'OPEN' and pr['isCrossRepository'] else pr['state']


def main():
    merged = gh('pr', 'list', '-R', HENGLA, '--state', 'merged', '--limit', '15', '--json', 'body')
    ref, why = choose(os.environ.get('PR_BODY', ''), state, [p['body'] for p in merged])
    print(f'Arati: {why}', file=sys.stderr)
    print(ref)


if __name__ == '__main__':
    main()
