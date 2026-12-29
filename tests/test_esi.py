"""独立核对 ESI、SSC 常量、映射记录与线上数据布局。"""
import re
from pathlib import Path
import xml.etree.ElementTree as ET
import subprocess
import sys

subprocess.run([sys.executable,"tools/axis_catalog.py","--check"],check=True)
inc=Path("Middlewares/Third_Party/EtherCAT/Inc")
cfg=(inc/"ecat_def.h").read_bytes().decode("latin1")
od=(inc/"axis_catalog.inc").read_text(encoding="utf8")
def define(k):
    return int(re.search(r"^#define\s+"+k+r"\s+(\w+)",cfg,re.M)[1],0)
def num(s):
    return int(s.replace("#x","0x"),0)

root=ET.parse("iRDT-CIA402.xml")
dev=root.find(".//Device")
assert dev.findtext("Type")=="AxisForge" and not dev.findall("Slots")
ids=[num(root.findtext("Vendor/Id")),num(dev.find("Type").get("ProductCode")),
     num(dev.find("Type").get("RevisionNo")),0]
assert ids==[define(i) for i in ["VENDOR_ID","PRODUCT_CODE","REVISION_NUMBER","SERIAL_NUMBER"]]
assert not define("FOE_SUPPORTED") and not define("BOOTSTRAPMODE_SUPPORTED") and dev.find("Mailbox/FoE") is None
assert [i.text for i in dev.findall("Fmmu")]==["Outputs","Inputs","MBoxState"]
assert [num(i.get("DefaultSize")) for i in dev.findall("Sm")]==[128,128,24,22]
assert [num(i.text) for i in dev.findall("Dc/OpMode/AssignActivate")]==[0,0x300]
objs={num(i.findtext("Index")):i for i in dev.findall("Profile/Dictionary/Objects/Object")}
assert len(objs)==len(dev.findall("Profile/Dictionary/Objects/Object"))
# 新增闭环与诊断对象不得改变原有 PDO 布局。
assert {0x2273,0x2274,0x2400,0x2413,0x2420,0x2433} <= set(objs)
assert not any(0x2440 <= i < 0x2494 for i in objs)
assert sum(0x3000<=i<0x6000 for i in objs)==189
base={0x1000,0x1001,0x1008,0x1009,0x100a,0x1018,0x10f1,0x1c00,0x1c32,0x1c33}
assert set(objs)==base|{int(x,16) for x in re.findall(r"\{NULL,NULL,0x([0-9a-f]+),",od) if x!="ffff"}
def defaults(i):
    return [int.from_bytes(bytes.fromhex(n.text),"little") for n in objs[i].findall(".//DefaultData")]
assert defaults(0x1018)==[4]+ids
assert defaults(0x1000)==[define("DEVICE_PROFILE_TYPE")]
for i in (0x1c32,0x1c33):
    assert defaults(i)[3:5]==[0x4006,define("MIN_PD_CYCLE_TIME")]
for tag,baseid,sizes,standard,extra in [
    ("RxPdo",0x1600,[24,6,6,26],"6040 607a 60ff 6060 0 6071 60b0 60b1 60b2","2101"),
    ("TxPdo",0x1a00,[22,6,6,30],"6041 6064 606c 6061 0 6077 603f 60f4 2100","2102 2103 2104")]:
    full=[int(i,16) for i in standard.split()]
    assert len(dev.findall(tag))==4
    for k,pdo in enumerate(dev.findall(tag)):
        idx=num(pdo.findtext("Index"))
        assert idx==baseid+k
        entries=pdo.findall("Entry")
        indices=[num(e.findtext("Index")) for e in entries]
        assert indices==[full,full[:2],[full[0],full[2]],full+[int(i,16) for i in extra.split()]][k]
        widths=[int(e.findtext("BitLen")) for e in entries]
        assert sum(widths)==8*sizes[k]
        values=[(i<<16)+b for i,b in zip(indices,widths)]
        assert defaults(idx)==[len(values)]+values
        row=next(line for line in od.splitlines() if f"obj{idx:04x} =" in line)
        assert [int(x,16) for x in re.findall("0x[0-9a-f]+",row)]==values
        for e,i,b in zip(entries,indices,widths):
            if i:
                assert e.findtext("DataType")==objs[i].findtext("Type")
                assert int(objs[i].findtext("BitSize"))==b
assert defaults(0x1c12)==[1,0x1600] and defaults(0x1c13)==[1,0x1a00]
print("ESI / SSC identity, sync, dictionary and fixed mapping ABI: PASS")
