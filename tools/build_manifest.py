#!/usr/bin/env python3
"""Bind clean CI Hengla/Pico artifacts to source and embedded build identity."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile


def image_identity(image, elf):
    # ESP image header + first segment header precede the 256-byte app descriptor.
    if len(image) < 288 or image[0] != 0xE9 or struct.unpack_from('<I', image, 32)[0] != 0xABCD5432:
        raise ValueError('Missing ESP application descriptor')
    embedded = image[176:208]
    if embedded != hashlib.sha256(elf).digest():
        raise ValueError('Embedded ELF identity does not match firmware.elf')
    return embedded.hex()


def linker_identity(note):
    if len(note) != 36 or struct.unpack_from('<III', note) != (4, 20, 3) or note[12:16] != b'GNU\0':
        raise ValueError('Missing GNU SHA-1 build identity')
    if not any(note[16:]):
        raise ValueError('Zero GNU build identity')
    return note[16:].hex()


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
    pico = args.profile in ('pico', 'pico-m1-gp13')
    backend = 'pio-dshot' if pico else ('rmt' if '-D THRUSTER_BACKEND=THRUSTER_RMT' in flags else 'pico-uart')
    build = root / '.pio' / 'build' / args.profile
    names = ('firmware.elf', 'firmware.bin', 'firmware.uf2' if pico else 'firmware.map')
    if args.profile.startswith('esp32-icm-mongla'):
        names += ('bootloader.bin',)
    artifacts = {name: (build / name).read_bytes() for name in names}
    if 'bootloader.bin' in artifacts:
        for name in ('bootloader.bin', 'firmware.bin'):
            header = artifacts[name][:4]
            if len(header) != 4 or header[0] != 0xe9 or header[2:] != bytes((2, 0x2f)):
                raise ValueError(f'{name} must use DIO, 4 MiB and 80 MHz')
    toolchain_name = 'toolchain-rp2040-earlephilhower' if pico else 'toolchain-xtensa-esp32'
    toolchain_dir = args.core_dir / 'packages' / toolchain_name
    toolchain = json.loads((toolchain_dir / 'package.json').read_text())
    if pico:
        objcopy = toolchain_dir / 'bin' / ('arm-none-eabi-objcopy.exe' if sys.platform == 'win32' else 'arm-none-eabi-objcopy')
        with tempfile.TemporaryDirectory() as temporary:
            note_path = Path(temporary) / 'build-note.bin'
            subprocess.run([str(objcopy), '--dump-section', f'.note.gnu.build-id={note_path}',
                            str(build / 'firmware.elf'), str(Path(temporary) / 'copy.elf')], check=True)
            note = note_path.read_bytes()
        full_id = linker_identity(note)
        if note not in artifacts['firmware.bin']:
            raise ValueError('Pico build note is missing from firmware.bin')
        elf_sha256 = hashlib.sha256(artifacts['firmware.elf']).hexdigest()
        header = (root / 'shared' / 'thruster_link_proto.h').read_text()
        revision_name, schema_name = 'TL_PROTOCOL_REV', 'TL_ID_SCHEMA'
    else:
        full_id = elf_sha256 = image_identity(artifacts['firmware.bin'], artifacts['firmware.elf'])
        header = (root / 'include' / 'config.h').read_text(encoding='utf-8')
        revision_name, schema_name = 'SROT_FW_BEHAVIOUR_REV', 'SROT_BUILD_ID_SCHEMA'
    revision = int(re.search(r'^#define ' + revision_name + r'\s+(\d+)', header, re.M)[1])
    schema = int(re.search(r'^#define ' + schema_name + r'\s+(\d+)', header, re.M)[1])
    import platformio
    manifest = {
        'manifest_schema': 1,
        'component': 'pico' if pico else 'hengla',
        'identity_schema': schema,
        'build_id': full_id[:32],
        'identity_algorithm': 'gnu-linker-sha1-prefix128' if pico else 'elf-sha256-prefix128',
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
    print(f"{manifest['component']} identity {manifest['build_id']} profile {args.profile}")


if __name__ == '__main__':
    main()
