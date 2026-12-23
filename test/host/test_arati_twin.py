"""The rule that lets one change land in two repositories (tools/arati_twin.py)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from arati_twin import choose, named  # noqa: E402

STATES = {7: 'OPEN', 8: 'MERGED', 9: 'CLOSED', 6: 'FORK'}


def refuses(call):
    try:
        call()
    except SystemExit:
        return True
    return False


assert named('Arati: Compasless/arati_ws#7') == named('x\r\nArati: #7\r\ny') == 7
assert named('Arati: https://github.com/Compasless/arati_ws/pull/7') == 7
# Prose that mentions Arati, and anything that is not only a number, names no twin.
for text in ('', None, 'see Arati: #7 for more', 'Arati: none', 'Arati: #7; rm -rf /', 'Arati: other/repo#7'):
    assert named(text) is None, text
assert refuses(lambda: named('Arati: #7\nArati: #8'))

assert choose('Arati: #7', STATES.get, [])[0] == 'refs/pull/7/head'
assert choose('Arati: #8', STATES.get, [])[0] == 'refs/heads/main'
assert refuses(lambda: choose('Arati: #9', STATES.get, []))
# Code from a fork never runs here, named or left behind by an earlier merge.
assert refuses(lambda: choose('Arati: #6', STATES.get, []))
assert choose('', STATES.get, ['Arati: #6'])[0] == 'refs/heads/main'
# Main already holds the firmware half of 7: nobody else's change may be judged without it.
assert choose('', STATES.get, ['Arati: #8', 'Arati: #7'])[0] == 'refs/pull/7/head'
assert choose('', STATES.get, ['Arati: #8', ''])[0] == 'refs/heads/main'
print('Arati twin: named, inherited, merged and refused as written')
