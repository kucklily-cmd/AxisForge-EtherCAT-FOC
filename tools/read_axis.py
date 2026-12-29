"""仅在隔离网卡上做 PRE-OP 诊断，不写 SDO、不请求 OP、不发送输出 PDO。"""
import argparse
import pysoem

parser=argparse.ArgumentParser()
parser.add_argument("interface",help="dedicated adapter name, as listed by pysoem.find_adapters()")
args=parser.parse_args()
master=pysoem.Master()
master.open(args.interface)
try:
    if not master.config_init():
        raise SystemExit("No slaves")
    for i,slave in enumerate(master.slaves):
        print(i,slave.name,hex(slave.man),hex(slave.id),hex(slave.rev))
        if (slave.man,slave.id,slave.rev)!=(9,0x26483052,0x20111):
            continue
        for index,sub in [(0x1008,0),(0x1018,3),(0x603f,0),(0x6041,0),(0x6076,0),
                          (0x1c12,1),(0x1c13,1),(0x2100,0),(0x2110,0),(0x2112,0)]:
            print(f"  {index:04X}:{sub}  {slave.sdo_read(index,sub).hex()}")
finally:
    master.close()
