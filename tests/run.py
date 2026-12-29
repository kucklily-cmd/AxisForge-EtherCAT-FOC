"""编译并运行控制及参数存储的主机测试，不连接或烧录开发板。"""
import os
import sys
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory

root = Path(__file__).resolve().parents[1]
sources = {
    "axis": ["axis_sense", "axis_params", "axis_encoder", "axis_prediction", "axis_calibration", "axis_control"],
    "board": ["axis_sense", "axis_params", "axis_encoder", "axis_prediction", "axis_calibration", "axis_control", "axis_board", "axis_link", "axis_network", "axis_temperature", "axis_protection", "axis_supervisor"],
    "encoder": ["axis_sense", "axis_params", "axis_encoder", "axis_prediction", "axis_calibration"],
    "store": ["axis_store"],
    "pram": [],
    "protection": ["axis_sense","axis_params","axis_encoder","axis_prediction","axis_control","axis_temperature","axis_protection"],
}
with TemporaryDirectory() as temp:
    for test, modules in sources.items():
        exe = Path(temp) / (test + ".exe")
        run([os.environ.get("CC", "gcc"), "-std=c99", "-O2", "-Wall", "-Wextra",
             "-Werror", "-pedantic", "-Itests/mock", "-IFOC/servo",
             "-IMiddlewares/Third_Party/EtherCAT/Inc",
             *(["tests/test_network.c"] if test=="board" else []),
             f"tests/test_{test}.c", *(f"FOC/servo/{m}.c" for m in modules),
             "-lm", "-o", exe], cwd=root, check=True)
        run([exe], cwd=root, check=True)

run([sys.executable, "-B", "tests/test_identify.py"], cwd=root, check=True)
run([sys.executable, "-B", "tests/test_lut.py"], cwd=root, check=True)
run([sys.executable, "-B", "tests/test_esi.py"], cwd=root, check=True)
