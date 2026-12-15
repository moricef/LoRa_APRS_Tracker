"""Check the Tracker decoder against an external dev.2 reference checkout."""
import subprocess
import sys
from pathlib import Path

decoder = Path(__file__).resolve().parents[2] / ".pio/lacf_host/check"
vectors = Path(sys.argv[1]) / "test"
for suffix, count in (("v2", 546), ("reject_v2", 51), ("v1", 537)):
    path = vectors / f"vectors_hb3_{suffix}.txt"
    total = 0
    for number, line in enumerate(path.read_text().splitlines(), 1):
        if not line or line.startswith("#"):
            continue
        frame, expected = line.split()[:2]
        if frame == "-":  # An encoder refusal has no bytes to decode.
            continue
        total += 1
        result = subprocess.run([decoder, "decode", frame], capture_output=True)
        if suffix == "v2":
            ok = result.returncode == 0 and result.stdout == bytes.fromhex(expected) + b"\n"
        else:
            ok = result.returncode == 1 and not result.stdout
        if not ok:
            sys.exit(f"Unexpected result at {path}, line {number}")
    if total != count:
        sys.exit(f"{path} contains {total} frames, expected {count}")
    print(path.name, total, "OK")
