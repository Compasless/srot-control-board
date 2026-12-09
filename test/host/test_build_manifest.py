"""Exercise the ESP descriptor parser without an ESP32 toolchain."""
import hashlib
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from build_manifest import image_identity, linker_identity


class BuildManifestTests(unittest.TestCase):
    def image(self, elf):
        image = bytearray(288)
        image[0] = 0xE9
        struct.pack_into('<I', image, 32, 0xABCD5432)
        image[176:208] = hashlib.sha256(elf).digest()
        return image

    def test_source_or_profile_change_has_a_distinct_identity(self):
        first, second = b'first linked application', b'another profile or source'
        self.assertEqual(image_identity(self.image(first), first), hashlib.sha256(first).hexdigest())
        self.assertNotEqual(image_identity(self.image(first), first)[:32],
                            image_identity(self.image(second), second)[:32])

    def test_mismatched_artifact_is_rejected(self):
        with self.assertRaises(ValueError):
            image_identity(self.image(b'one'), b'another')

    def test_invalid_or_short_image_is_rejected(self):
        for image in (b'', bytes(288), self.image(b'one')[:207]):
            with self.assertRaises(ValueError):
                image_identity(image, b'one')

    def test_pico_build_note(self):
        identity = hashlib.sha1(b'linked Pico application').digest()
        note = struct.pack('<III', 4, 20, 3) + b'GNU\0' + identity
        self.assertEqual(linker_identity(note), identity.hex())
        for invalid in (b'', note[:35], bytes(36), note[:16] + bytes(20)):
            with self.assertRaises(ValueError):
                linker_identity(invalid)


if __name__ == '__main__':
    unittest.main()
