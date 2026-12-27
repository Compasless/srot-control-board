"""The documents: every link lands, and the root holds only the ones a reader starts from.

Twenty documents had piled up in the root by 2026-12, most of them dated hand-offs. A record of
a day goes in docs/history/; a reference that is kept true goes in docs/.
"""
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
AT_ROOT = {'README.md', 'AGENTS.md', 'SECURITY.md', 'ARCHITECTURE.md', 'ALGORITHMS.md', 'COMPANION_COMMS.md',
           'JETSON_COMMS.md', 'HARDWARE.md', 'PARAMETERS.md'}


def tracked():
    names = subprocess.run(['git', 'ls-files', '-co', '--exclude-standard', '*.md'], cwd=ROOT, check=True,
                           capture_output=True, text=True).stdout.split('\n')
    return [Path(n) for n in names if n and not n.startswith('lib/') and (ROOT / n).is_file()]


def broken(path, text):
    links = re.findall(r'\]\(([^)#\s]+)(?:#[^)\s]*)?\)', text)
    return [f'{path}: {t}' for t in links
            if not re.match(r'[a-z]+:', t) and not (ROOT / path.parent / t).exists()]


files = tracked()
assert files, 'no documents found'
assert broken(Path('README.md'), '[x](gone.md)'), 'the check cannot fail'
bad = [b for f in files for b in broken(f, (ROOT / f).read_text(encoding='utf-8'))]
assert not bad, 'links that do not land:\n' + '\n'.join(bad)
extra = {f.name for f in files if len(f.parts) == 1} - AT_ROOT
assert not extra, f'{sorted(extra)}: a dated record goes in docs/history/, a reference in docs/'
history = (ROOT / 'docs/history/README.md').read_text(encoding='utf-8')
unlisted = [f.name for f in files if f.parent == Path('docs/history') and f.name != 'README.md' and f.name not in history]
assert not unlisted, f'docs/history/README.md does not list {unlisted}'
print(f'{len(files)} documents: every link lands')

# Every parameter has its row and a sentence, made from the code (tools/gen_parameters.py).
got = subprocess.run(['python3', 'tools/gen_parameters.py', '--check'], cwd=ROOT, capture_output=True, text=True)
assert got.returncode == 0, got.stdout + got.stderr
