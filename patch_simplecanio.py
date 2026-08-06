"""Correct SimpleCANio 1.0.0's ESP32 TWAI issues at build time.

The upstream backend tests the enum constant ``CanMode::CAN_LOOPBACK`` rather
than the instance's ``mode`` member.  Since that constant is non-zero, every
ESP32 build otherwise runs in TWAI_MODE_NO_ACK.  It also returns ``CAN_OK``
(whose value is zero) directly from a bool ``begin()``, inverting success and
failure.  Keep these guarded patches until the released library is corrected.
The substitutions deliberately normalize both pristine and previously patched
source.  The old plain ``str.replace`` was not idempotent because its search
text was a suffix of its replacement; every build added another ``mode ==``
and alternated the generated firmware between NORMAL and NO_ACK mode.
"""

from pathlib import Path
import re

Import("env")

source = (
    Path(env.subst("$PROJECT_LIBDEPS_DIR"))
    / env.subst("$PIOENV")
    / "SimpleCANio"
    / "src"
    / "esp"
    / "twai"
    / "CAN.cpp"
)

if not source.exists():
    raise RuntimeError(f"SimpleCANio source not found; cannot apply TWAI fixes: {source}")

contents = source.read_text()
original_contents = contents

# Match the upstream expression and any number of old, accidentally repeated
# ``mode ==`` prefixes, then replace the whole expression exactly once.
mode_pattern = re.compile(
    r"(?:mode\s*==\s*)*CanMode::CAN_LOOPBACK\s*\?\s*"
    r"TWAI_MODE_NO_ACK\s*:\s*TWAI_MODE_NORMAL"
)
fixed_mode = (
    "mode == CanMode::CAN_LOOPBACK "
    "? TWAI_MODE_NO_ACK : TWAI_MODE_NORMAL"
)
contents, mode_matches = mode_pattern.subn(fixed_mode, contents, count=1)
if mode_matches != 1:
    raise RuntimeError(
        "SimpleCANio TWAI mode code changed; review patch_simplecanio.py"
    )

start_pattern = re.compile(
    r"return\s+logStatus\('s',\s*twai_start\(\)\)\s*(?:==\s*CAN_OK)?\s*;"
)
fixed_start = "return logStatus('s',\n                     twai_start()) == CAN_OK;"
contents, start_matches = start_pattern.subn(fixed_start, contents, count=1)
if start_matches != 1:
    raise RuntimeError(
        "SimpleCANio begin() code changed; review patch_simplecanio.py"
    )

if contents != original_contents:
    source.write_text(contents)
    print("Normalized SimpleCANio ESP32 TWAI mode and begin() result")
else:
    print("SimpleCANio ESP32 TWAI fixes already normalized")
