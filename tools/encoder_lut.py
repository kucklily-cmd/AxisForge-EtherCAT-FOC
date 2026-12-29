"""使用工装同步测量值生成 AxisForge 编码器参数。"""
import argparse
import csv
import math
import statistics
import struct
from pathlib import Path

COUNTS, WIDTH = 16384, 512


def generate(rows, tolerance=8.0):
    if not 0 < tolerance <= 128:
        raise ValueError("invalid tolerance")
    groups = {(i, sign): [] for i in range(32) for sign in (-1, 1)}
    for row in rows:
        raw = int(row["raw_count"])
        ref = float(row["reference_rad"])
        sign = int(row["sweep"])
        if not 0 <= raw < COUNTS or sign not in (-1, 1) or not math.isfinite(ref):
            raise ValueError("invalid reference sample")
        # 参考角与传感器角应同向，且原点大致重合。
        error = math.remainder(math.remainder(ref, math.tau) * COUNTS / math.tau - raw, COUNTS)
        if abs(error) > 128:
            raise ValueError("reference mismatch or excessive eccentricity")
        key = ((raw + WIDTH // 2) // WIDTH) % 32
        distance = math.remainder(raw - key * WIDTH, COUNTS)
        if abs(distance) <= WIDTH // 4:
            groups[key, sign].append(error)
    table = {}
    for i in range(32):
        pair = [groups[i, sign] for sign in (-1, 1)]
        if min(map(len, pair)) < 3:
            raise ValueError(f"insufficient bidirectional coverage at node {i}")
        a, b = map(statistics.median, pair)
        if abs(a - b) > tolerance or any(max(g)-min(g) > 2*tolerance for g in pair):
            raise ValueError(f"non-repeatable node {i}")
        table[700+i] = (a+b)/2
    return table


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--extract", action="store_true", help="export raw trace request 3 as CSV")
    parser.add_argument("--tolerance", type=float, default=8)
    args = parser.parse_args()
    if args.extract:
        data = args.input.read_bytes()
        if len(data) != 1024*32:
            parser.error("expected exactly 1024 trace rows")
        rows = list(struct.iter_unpack("<6fII", data))
        if any(any(r[:6]) or r[6] >= COUNTS for r in rows):
            parser.error("invalid passive trace")
        fields = ["cycles", "raw_count", "reference_rad", "sweep"]
        output = [(r[7], r[6], "", "") for r in rows]
    else:
        with args.input.open(encoding="utf-8-sig", newline="") as stream:
            table = generate(csv.DictReader(stream), args.tolerance)
        fields, output = ["id", "value"], table.items()
    with args.output.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(output)


if __name__ == "__main__":
    main()
