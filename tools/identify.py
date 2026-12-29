"""AxisForge 被动参数辨识，使用 Python 3.8 或以上版本，不写入硬件。"""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean
import struct

FIELDS = ("t_s", "id_a", "iq_a", "vd_v", "vq_v", "rpm")
ROW = struct.Struct("<6fII")
PP = 7
RAD = math.tau / 60


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def decode(blob, lag, radius, legacy=False):
    """转换完整的 Keil 内存转储，lag 的单位是抽取后实际保存的行。"""
    require(len(blob) == ROW.size * 1024, "expected 32768 raw bytes")
    require(0 <= lag <= 8 and 1 <= radius <= 128, "invalid lag or speed radius")
    raw = list(ROW.iter_unpack(blob))
    pos, t = [0], [0.0]
    for i, row in enumerate(raw):
        require(all(math.isfinite(x) for x in row) and row[5] > 0 and row[6] < 16384,
                "invalid trace sample")
        if i:
            dt = (row[7] - raw[i-1][7]) & 0xffffffff
            require(4250 <= dt <= 174250, "invalid cycle counter")
            t.append(t[-1] + dt / 170e6)
            pos.append(pos[-1] + ((row[6] - raw[i-1][6] + 8192) % 16384 - 8192))
    for i in range(lag, len(raw)):
        a, b, c, _, _, bus, count, _ = raw[i]
        alpha, beta = (2*a-b-c)/3, (b-c)/math.sqrt(3)
        angle = count * PP * math.tau / 16384
        cs, sn = math.cos(angle), math.sin(angle)
        lo, hi = max(i-radius, 0), min(i+radius, len(raw)-1)
        rpm = (pos[hi]-pos[lo]) * 60 / (16384 * (t[hi]-t[lo]))
        # 电压由 PWM 指令重建，未使用电机端电压探头。
        old = raw[i-lag]
        d = (old[6] - count) * PP * math.tau / 16384
        # 新固件用指令当拍的实测母线归一化，旧版本固定为 12 V。
        # 仅对输出生效时与指令当拍的母线差做修正，避免重复乘以 Vbus/12。
        scale = bus / (12 if legacy else old[5])
        vd = (old[3]*math.cos(d) - old[4]*math.sin(d)) * scale
        vq = (old[3]*math.sin(d) + old[4]*math.cos(d)) * scale
        yield (t[i], alpha*cs+beta*sn, beta*cs-alpha*sn, vd, vq, rpm)


def control_rows(blob):
    """请求 4 复用每行 32 字节的录波缓冲区，保留原辨识数据格式。"""
    require(len(blob) == ROW.size * 1024, "expected 32768 raw bytes")
    previous = None
    cycles = 0
    for row in ROW.iter_unpack(blob):
        require(all(math.isfinite(x) for x in row[:6]), "invalid control sample")
        if previous is not None:
            dt = (row[7] - previous) & 0xffffffff
            require(4250 <= dt <= 1704250, "invalid control trace interval")
            cycles += dt
        previous = row[7]
        yield (cycles/170e6, *row[:7])


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = [tuple(float(r[k]) for k in FIELDS) for r in csv.DictReader(stream)]
    require(len(rows) >= 8 and all(math.isfinite(x) for row in rows for x in row),
            f"{path}: too few samples or nonfinite data")
    dt = [b[0]-a[0] for a, b in zip(rows, rows[1:])]
    require(min(dt) > 0 and max(dt) < 1.8*min(dt), f"{path}: timing gap or unordered samples")
    return rows


def fit(pairs, min_span, upper):
    require(len(pairs) >= 5, "need at least five independent intervals")
    xs, ys = zip(*pairs)
    require(max(xs)-min(xs) >= min_span, "insufficient excitation")
    x0, y0 = mean(xs), mean(ys)
    xx = sum((x-x0)**2 for x in xs)
    yy = sum((y-y0)**2 for y in ys)
    require(yy > 0, "constant response")
    slope = sum((x-x0)*(y-y0) for x, y in pairs)/xx
    offset = y0-slope*x0
    error = sum((y-offset-slope*x)**2 for x, y in pairs)
    r2 = 1-error/yy
    require(0 < slope <= upper and r2 >= 0.90,
            f"reject slope={slope:.6g}, R2={r2:.4f} (check units, delay and signal)")
    return dict(value=slope, r2=r2, intercept=offset, n=len(pairs))


def estimate(kind, runs, window=1, rs=None, ld=None, lq=None, kt=None, friction=None):
    """每次采集独立连续，计算差分时不能跨越两次采集的边界。"""
    require(window >= 1, "window must be positive")
    if kind in ("ld", "lq", "flux"):
        require(rs is not None and 0 < rs <= 100, "supply positive phase --rs (ohm)")
    if kind in ("flux", "inertia"):
        require(ld is not None and 0 < ld <= 1, "supply --ld (H)")
    if kind == "inertia":
        require(lq is not None and 0 < lq <= 1 and kt is not None and 0 < kt <= 100
                and friction is not None and 0 <= friction <= 10,
                "supply --lq (H), --kt (Nm/A) and --friction (Nm s/rad)")
    pairs = []
    for rows in runs:
        if kind in ("rs", "ld", "lq"):
            require(max(abs(r[5]) for r in rows) < 2, "rotor must be stationary")
        if kind == "rs":
            # 每个文件对应一个稳定的直流平台，跨多个电平拟合。
            require(max(r[1] for r in rows)-min(r[1] for r in rows) < 0.03,
                    "unstable DC plateau")
            pairs.append((mean(r[1] for r in rows), mean(r[3] for r in rows)))
            continue
        for j in range(0, len(rows)-window, window):
            a, b = rows[j], rows[j+window]
            dt = b[0]-a[0]
            # 电流用梯形积分，电压取以该采样点为终点的区间值。
            block = rows[j:j+window+1]
            def avg(k):
                return sum((x[k]+y[k])*(y[0]-x[0]) for x,y in zip(block, block[1:]))/(2*dt)
            def voltage(k):
                return sum(y[k]*(y[0]-x[0]) for x,y in zip(block, block[1:]))/dt
            if kind in ("ld", "lq"):
                k = 1 if kind == "ld" else 2
                pairs.append(((b[k]-a[k])/dt, voltage(k+2)-rs*avg(k)))
            elif kind == "flux":
                we = avg(5)*RAD*PP
                require(abs(we) > 10, "exclude low-speed flux samples")
                # 对非稳态数据提供 Lq，以扣除电感压降。
                slope = (b[2]-a[2])/dt
                require(lq is not None or abs(slope) < 1, "varying Iq requires --lq")
                emf = voltage(4)-rs*avg(2)-(lq or 0)*slope-we*ld*avg(1)
                pairs.append((we, emf))
            else:
                accel = (b[5]-a[5])*RAD/dt
                # 计入磁阻转矩，以拟合截距表示恒定负载。
                torque = (kt+1.5*PP*(ld-lq)*avg(1))*avg(2)-friction*avg(5)*RAD
                pairs.append((accel, torque))
    specs = {"rs": (306, "ohm", 0.1, 100), "ld": (301, "H", 10, 1),
             "lq": (302, "H", 10, 1), "flux": (303, "Wb", 20, 1),
             "inertia": (304, "kg*m^2", 5, 10)}
    pid, unit, span, upper = specs[kind]
    return dict(parameter=kind, id=pid, unit=unit, **fit(pairs, span, upper))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=["control","decode", "rs", "ld", "lq", "flux", "inertia"])
    parser.add_argument("files", type=Path, nargs="+")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--legacy-12v", action="store_true",help="decode old fixed-bus firmware traces")
    parser.add_argument("--pi-hz", type=float, help="offline starting gains for ld/lq with --rs")
    parser.add_argument("--lag", type=int, default=1)
    parser.add_argument("--radius", type=int, default=20)
    parser.add_argument("--window", type=int, default=1)
    for option in ("rs", "ld", "lq", "kt", "friction"):
        parser.add_argument("--"+option, type=float)
    global PP
    parser.add_argument("--poles", type=int, choices=range(1, 33), default=7)
    args = parser.parse_args()
    PP = args.poles
    try:
        if args.kind in ("decode","control"):
            require(len(args.files) == 1 and args.output, "one .bin and --output NEW.csv required")
            raw = args.files[0].read_bytes()
            if args.kind == "control":
                rows = list(control_rows(raw))
                header = ("t_s","iq_ref_a","iq_a","speed_ref_rpm","rpm","cmd_deg","motor_filtered_deg","rx_total")
            else:
                rows = list(decode(raw, args.lag, args.radius, args.legacy_12v))
                header = FIELDS
            with args.output.open("x", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(header)
                writer.writerows(rows)
        else:
            if args.lq is not None:
                require(0 < args.lq <= 1, "invalid --lq")
            result = estimate(args.kind, [read(path) for path in args.files],
                              args.window, args.rs, args.ld, args.lq, args.kt, args.friction)
            if args.pi_hz is not None:
                require(args.kind in ("ld","lq") and args.rs and args.rs > 0 and 0 < args.pi_hz < 10000,
                        "PI estimate needs ld or lq, positive Rs and 0 < bandwidth < Nyquist")
                wc = math.tau * args.pi_hz
                result["ideal_pi"] = {"kp_V_per_A": result["value"] * wc,
                                      "ki_V_per_A_s": args.rs * wc,
                                      "warning": "RL model only, check delays and saturation before tuning"}
            print(json.dumps(result, indent=2, allow_nan=False))
    except (KeyError, OSError, TypeError, ValueError, ArithmeticError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
