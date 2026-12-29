"""构造含固定传感器偏置与负载偏置的 dq 轴测量数据。"""
import csv
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import identify as m

rs, ld, lq, flux, inertia = 0.37, 0.0002, 0.00035, 0.006, 0.000013
kt = 1.5*m.PP*flux
friction = 0.00002


def check(kind, runs, truth, **params):
    fit = m.estimate(kind, runs, **params)
    assert abs(fit["value"]/truth - 1) < 0.001, fit
    assert fit["r2"] > 0.999, fit


def reject(func):
    try:
        func()
    except ValueError:
        return
    raise AssertionError("invalid identification was accepted")


dc = [[(n/20000, x, 0, rs*x+0.02, 0, 0) for n in range(40)]
      for x in [-0.4, -0.2, 0.1, 0.2, 0.3]]
check("rs", dc, rs)
reject(lambda: m.estimate("rs", dc[:1]*5))
for axis, inductance in [("ld", ld), ("lq", lq)]:
    # 方波电压下 RL 电路的精确离散响应。
    rows = []
    i = 0
    for n in range(1024):
        v = 0.12 if n % 100 < 50 else -0.12
        i = v/rs + (i - v/rs)*math.exp(-rs/inductance/20000)
        rows.append((n/20000, i, 0, v, 0, 0) if axis == "ld"
                    else (n/20000, 0, i, 0, v, 0))
    check(axis, [rows], inductance, rs=rs, window=4)
    reject(lambda: m.estimate(axis, [rows]))
runs = []
for rpm in (200, 450, 650):
    vq = 0.1*rs + rpm*m.RAD*m.PP*(flux + ld*0.05) + 0.01
    runs.append([(n/1000, 0.05, 0.1, 0, vq, rpm) for n in range(100)])
check("flux", runs, flux, rs=rs, ld=ld, window=10)
reject(lambda: m.estimate("flux", runs[:1], rs=rs, ld=ld))
reject(lambda: m.estimate("lq", runs, rs=rs))

rows = []
for n in range(1024):
    t = n/1000
    omega = 50+10*math.sin(20*t)
    iq = (inertia*200*math.cos(20*t)+friction*omega+0.003)/kt
    rows.append((t, 0, iq, 0, 0, omega/m.RAD))
check("inertia", [rows], inertia, window=10, kt=kt, ld=ld, lq=lq, friction=friction)

# 检查编码器与周期计数器回绕、电压延迟及文件回读。
blob = bytearray()
for i in range(1024):
    count = (16380+2*i) % 16384
    a = m.PP*math.tau*count/16384
    ia = -0.2*math.sin(a)
    ib = -0.2*math.sin(a - math.tau/3)
    blob += m.ROW.pack(ia, ib, -ia-ib, 0, 1, 12, count, (2**32-9000+i*8500) % 2**32)
control = list(m.control_rows(blob))
assert len(control)==1024 and abs(control[-1][0]-1023/20000)<1e-10
sample = b"".join(m.ROW.pack(0,0,0,0,1,9,0,i*8500) for i in range(1024))
assert next(m.decode(sample,1,10))[4] == 1.0
assert next(m.decode(sample,1,10,True))[4] == .75
trace = list(m.decode(blob, 1, 10))
assert len(trace) == 1023
assert max(abs(r[2]-0.2) for r in trace) < 1e-6
assert abs(trace[30][5]-2*20000*60/16384) < 1e-6
reject(lambda: list(m.decode(blob[:-1], 1, 10)))
with TemporaryDirectory() as tmp:
    path = Path(tmp)/"trace.csv"
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(m.FIELDS)
        w.writerows(trace)
    assert m.read(path) == trace
print("identification + trace: PASS")
