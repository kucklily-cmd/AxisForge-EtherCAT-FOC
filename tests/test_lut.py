import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from encoder_lut import generate

rows = []
for sign in (1, -1):
    for count in range(0, 16384, 16):
        angle = math.tau * count / 16384
        rows.append(dict(raw_count=count, sweep=sign,
                         reference_rad=angle + math.tau*10*math.cos(angle)/16384))
table = generate(rows)
assert len(table) == 32
for i in range(32):
    assert abs(table[700+i]-10*math.cos(math.tau*i/32)) < .05
for invalid in [rows[:1024], rows + [dict(raw_count=0, reference_rad=math.nan, sweep=1)],
                rows + [dict(raw_count=1, reference_rad=.5, sweep=1)]]:
    try:
        generate(invalid)
    except ValueError:
        continue
    raise AssertionError("invalid fixture input accepted")
print("encoder LUT: PASS")
