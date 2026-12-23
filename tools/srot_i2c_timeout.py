"""Link our copy of ESP-IDF's I2C driver in place of the framework's (vendor/idf-i2c)."""

import json
from pathlib import Path

Import("env")

# The copy is ESP-IDF 4.4.7's, which is what this framework was built from. Another framework
# needs another copy: see vendor/idf-i2c/README.md.
_FRAMEWORK = "framework-arduinoespressif32"
_FRAMEWORK_VERSION = "3.20017.241212+sha.dcc1105b"

framework = Path(env.PioPlatform().get_package_dir(_FRAMEWORK))
version = json.loads((framework / "package.json").read_text(encoding="utf-8"))["version"]
if version != _FRAMEWORK_VERSION:
    raise RuntimeError(f"vendor/idf-i2c is ESP-IDF 4.4.7's driver: requalify it for Arduino framework {version}")

# As a regular object its public symbols resolve before the stock archive member, which stays
# unused. Both Arduino Wire ports use it.
env.BuildSources("$BUILD_DIR/bounded-i2c", "$PROJECT_DIR/vendor/idf-i2c")
