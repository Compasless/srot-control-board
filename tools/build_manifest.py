#!/usr/bin/env python3
"""Bind a clean CI ESP32 build to its checked source and embedded ELF identity."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess
import sys


def image_identity(image, elf):
    # ESP image header + first segment header precede the 256-byte app descriptor.
    if len(image) < 288 or image[0] != 0xE9 or struct.unpack_from('<I', image, 32)[0] != 0xABCD5432:
        raise ValueError('Missing ESP application descriptor')
    embedded = image[176:208]
    if embedded != hashlib.sha256(elf).digest():
        raise ValueError('Embedded ELF identity does not match firmware.elf')
    return embedded.hex()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', required=True)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--core-dir', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]

    def git(*arguments):
        return subprocess.check_output(['git', *arguments], cwd=root, text=True).strip()

    commit, tree = git('rev-parse', 'HEAD'), git('rev-parse', 'HEAD^{tree}')
    for filename, actual in [('source-commit.txt', commit), ('source-tree.txt', tree)]:
        if (args.evidence / filename).read_text().strip() != actual:
            raise ValueError('Source changed after the CI source record')
    if git('status', '--porcelain', '--untracked-files=all'):
        raise ValueError('CI release manifest requires the checked source to remain clean')

    config = json.loads(subprocess.check_output(
        [sys.executable, '-m', 'platformio', 'project', 'config', '--json-output'], cwd=root))
    settings = dict(dict(config)['env:' + args.profile])
    flags = settings['build_flags']
    backend = 'rmt' if '-D THRUSTER_BACKEND=THRUSTER_RMT' in flags else 'pico-uart'
    build = root / '.pio' / 'build' / args.profile
    artifacts = {name: (build / name).read_bytes() for name in ('firmware.elf', 'firmware.bin', 'firmware.map')}
    elf_sha256 = image_identity(artifacts['firmware.bin'], artifacts['firmware.elf'])
    header = (root / 'include' / 'config.h').read_text(encoding='utf-8')
    revision = int(re.search(r'^#define SROT_FW_BEHAVIOUR_REV\s+(\d+)', header, re.M)[1])
    schema = int(re.search(r'^#define SROT_BUILD_ID_SCHEMA\s+(\d+)', header, re.M)[1])
    toolchain = json.loads((args.core_dir / 'packages' / 'toolchain-xtensa-esp32' / 'package.json').read_text())
    import platformio
    manifest = {
        'manifest_schema': 1,
        'component': 'hengla',
        'identity_schema': schema,
        'build_id': elf_sha256[:32],
        'elf_sha256': elf_sha256,
        'compatibility_revision': revision,
        'source': {'commit': commit, 'tree': tree, 'dirty': False, 'patched': False},
        'profile': args.profile,
        'target': settings['board'],
        'output_backend': backend,
        'build_configuration': settings,
        'platformio_version': platformio.__version__,
        'toolchain': {'name': toolchain['name'], 'version': toolchain['version']},
        'resolved_packages': (args.evidence / 'resolved-packages.txt').read_text(),
        'artifacts': {name: {'sha256': hashlib.sha256(data).hexdigest(), 'size': len(data)}
                      for name, data in artifacts.items()},
    }
    (args.evidence / 'build-manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(f"Hengla identity {manifest['build_id']} profile {args.profile}")


if __name__ == '__main__':
    main()
