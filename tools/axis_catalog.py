"""同步生成 SSC 应用对象字典、单轴 ESI 和线上数据布局表。"""
from pathlib import Path
from xml.etree import ElementTree as ET
import re
import sys

root = Path(__file__).resolve().parents[1]
stack = root / "Middlewares/Third_Party/EtherCAT/Inc"
esi = root / "iRDT-CIA402.xml"
check = "--check" in sys.argv
types = dict(USINT=("UNSIGNED8",8), SINT=("INTEGER8",8), UINT=("UNSIGNED16",16),
             INT=("INTEGER16",16), UDINT=("UNSIGNED32",32), DINT=("INTEGER32",32),
             REAL=("REAL32",32))
fields = {}
objects = {}
records = {}
maps = {}
aliases = {}
def var(idx, typ, name, value, write=False):
    objects[idx] = (typ, name, value, write)

def rec(idx, name, items, writable=()):
    records[idx] = name, [("USINT","Count"),*items], writable

rec(0x1003, "Pre-defined error field", [("UDINT",f"History {i+1}") for i in range(4)], [0])
rec(0x1010, "Store parameters", [("UDINT","Save active parameters")], [1])
rec(0x1011, "Restore default parameters", [("UDINT","Load defaults into draft")], [1])
rec(0x607D, "Software position limit", [("DINT","Minimum"),("DINT","Maximum")],[1,2])
rec(0x60C2, "Interpolation time period", [("USINT","Value"),("SINT","Exponent")])
for idx,typ,name,expr in [
    (0x603F,"UINT","Error code","tx.error"),(0x6040,"UINT","Controlword","rx.control"),
    (0x6041,"UINT","Statusword","tx.status"),(0x605A,"INT","Quick stop option code","2"),
    (0x6060,"SINT","Modes of operation","rx.mode"),(0x6061,"SINT","Modes of operation display","tx.mode"),
    (0x6064,"DINT","Position actual value [0.0001 deg]","tx.position"),
    (0x606C,"DINT","Velocity actual value [rpm]","tx.velocity"),
    (0x6071,"INT","Target torque [permille]","rx.torque"),
    (0x6077,"INT","Torque actual value [permille]","tx.torque"),
    (0x607A,"DINT","Target position [0.0001 deg]","rx.position"),
    (0x6098,"SINT","Homing method (unsupported)","0"),
    (0x60B0,"DINT","Position offset [0.0001 deg]","rx.position_offset"),
    (0x60B1,"DINT","Velocity offset [rpm]","rx.velocity_offset"),
    (0x60B2,"INT","Torque offset [permille]","rx.torque_offset"),
    (0x60F4,"DINT","Following error actual value","tx.following"),
    (0x60FF,"DINT","Target velocity [rpm]","rx.velocity"),
    (0x6502,"UDINT","Supported drive modes","0x380"),
    (0x2100,"UINT","Axis flags","tx.flags"),(0x2101,"UINT","Master sequence","rx.sequence"),
    (0x2102,"UINT","Applied sequence","tx.sequence"),(0x2103,"UDINT","ADC timestamp [cycles]","tx.cycles"),
    (0x2104,"INT","Iq [mA]","tx.iq_ma")]:
    var(idx,typ,name,expr)
for i,(t,n,v,w) in enumerate([
    ("UINT","Parameter ID or fixture key","selector",1),("REAL","Selected draft value","draft_value",0),
    ("REAL","Calibration reference","reference",1),("UINT","Command","last_op",1),
    ("UINT","Last result","last_result",0),("UINT","Parameter schema","AXIS_SCHEMA",0)]):
    var(0x2000+i,t,n,v,w)
for idx,typ,name,pid in [
    (0x6072,"UINT","Max torque [permille]",807),(0x6075,"UDINT","Motor rated current [mA]",805),
    (0x6076,"UDINT","Motor rated torque [mNm]",804),(0x607C,"DINT","Home offset [0.0001 deg]",818),
    (0x6080,"UDINT","Max motor speed [rpm]",212),(0x6081,"UDINT","Profile velocity [rpm]",211),
    (0x6083,"UDINT","Profile acceleration [rpm/s]",808),(0x6084,"UDINT","Profile deceleration [rpm/s]",809),
    (0x6085,"UDINT","Quick stop deceleration [rpm/s]",810)]:
    aliases[idx]=pid
    var(idx,typ,name,"axis_i32(param * 10000)" if pid==818 else "axis_i32(param)",True)
src = (root/"FOC/servo/axis_params.c").read_text(encoding="utf8")
for pid,member,unit in re.findall(r'FIELD\((\d+),\s*([^,]+),\s*"([^"]*)"',src):
    fields[int(pid)]=(member,unit)
for pid,member,out,inp in re.findall(r'PID_FIELDS\((\d+), (\w+), "([^"]+)", "([^"]+)"',src):
    for off,(k,u) in enumerate(zip(["kp","ki","kd","d_hz","i_limit"],
                                   [out+"/"+inp,out+"/"+inp+"/s",out+"*s/"+inp,"Hz",out])):
        fields[int(pid)+off]=(member+"."+k,u)
for pid,(member,unit) in fields.items():
    var(0x3000+pid,"REAL",f"{pid} {member} [{unit}]","param",pid not in {600,601,605,606,607,609,610,611,612,613})

def monitor(index,group,ints,floats=""):
    for typ,names in [("UDINT",ints),("REAL",floats)]:
        for name in names.split():
            var(index,typ,group+"."+name,group+"."+name)
            index+=1

monitor(0x2110,"axis_bus","""valid_frames commands timeouts missed_sync overwritten rx_period_cycles
sync_period_cycles peak_jitter_cycles age_ticks dc timed_out running sync_count sync1_count lost_dc jitter_events
rx_count last_sync last_rx peak_latch_delay peak_rx_delay peak_feedback_age peak_sync_irq peak_pdi_irq
peak_pdo_in peak_pdo_out peak_spi3 peak_transport peak_sync_phase spi_errors csr_errors fifo_errors init_errors
emcy_dropped rx_jitter_cycles sync_phase peak_exti_dispatch al_code al_state""","reference_deg")
var(0x2140,"DINT","SYNC0 signed period error [cycles]","axis_bus.sync_error_cycles")
for k,name in enumerate(["current","speed","position"]):
    var(0x2141+k,"UDINT","Peak "+name+" loop [cycles]",f"axis_loop_peak[{k}]")
monitor(0x2150,"axis_fault_log","sequence tick code control","position_deg rpm iq")
monitor(0x2200,"axis_monitor","""samples revision loaded_at_boot energized fault aligned homed locked calibrating
storage_warning status trip raw_count bad_frames unlocks cal_stage cal_reason peak_cycles overruns late_intervals
peak_write_cycles half_period_misses peak_spi peak_feedback peak_drive peak_calibration peak_adc peak_interval missing_adc""",
"""ia ib ic id iq iq_target vd vq speed_ff_a dob_a motor_deg mechanical_rad electrical_rad park_rad inverse_rad
corrected_count velocity_rad_s electrical_rad_s joint_rad user_rad innovation_rad cal_peak cal_rms cal_repeat inferred_poles""")
monitor(0x2250,"axis_sense","lost_bus clipped result bus_valid zero_valid busy raw[0] raw[1] raw[2] raw[3]",
        "bus_raw_v bus_v zero[0] zero[1] zero[2] gain sigma[0] sigma[1] sigma[2] sigma[3]")


for i,label in enumerate(["Motor","Board"]):
    for k,key in enumerate("status adc stamp rejected samples warning hot raw_c ohms celsius rate peak fraction".split()):
        var(0x2300+0x10*i+k,"UDINT" if k<7 else "REAL",label+" NTC "+key,f"axis_ntc_latest()[{i}].{key}")
monitor(0x2320,"axis_guard.limit","peak_ms stall_ms stable_ms hot_load","heat fraction thermal allowed_a allowed_iq allowed_nm equivalent_a")
monitor(0x2330,"axis_guard.faults","active latched warnings first highest action head total")
monitor(0x2340,"axis_guard","sensor_age dma_errors ready verified watchdog_on stopping fast slow ms")
monitor(0x2350,"axis_guard.health","unhealthy late feeds reset_flags peak_fast peak_ms peak_temperature age.adc age.current age.main age.temperature age.ethercat")
for k in range(31):
    var(0x2360+k,"UDINT",f"Fault count bit {k}",f"axis_guard.faults.count[{k}]")
# 首次和最近一次保留原索引。历史码由标准 1003h 提供。
for i,title in enumerate(("Origin","Event -0")):
    prefix="axis_guard.faults.origin." if not i else "axis_guard.faults.latest."
    for k,key in enumerate("stamp tick causes status mode al cycles pwm ia ib ic id iq target volts motor_c board_c load rpm position".split()):
        var(0x2400+32*i+k,"UDINT" if k<8 else "REAL",title+" "+key,prefix+key)
var(0x2273,"UDINT","Peak ADC entry jitter [cycles]","axis_monitor.peak_jitter")
var(0x2274,"UDINT","Peak PDO to outer loop [cycles]","axis_monitor.peak_outer_delay")
var(0x2270,"REAL","Joint velocity [rad/s]","axis_monitor.velocity_rad_s*p->encoder.output_sign/p->encoder.ratio")
var(0x2271,"REAL","Estimated motor torque [Nm]","motor_nm")
var(0x2272,"REAL","Estimated joint torque [Nm]","motor_nm*p->encoder.output_sign*p->encoder.ratio*p->efficiency")
for base,title,layout in [
    (0x1600,"RxPDO",[0x6040,0x607a,0x60ff,0x6060,0,0x6071,0x60b0,0x60b1,0x60b2]),
    (0x1a00,"TxPDO",[0x6041,0x6064,0x606c,0x6061,0,0x6077,0x603f,0x60f4,0x2100])]:
    debug = [0x2101] if base==0x1600 else [0x2102,0x2103,0x2104]
    for k,items in enumerate([layout,layout[:2],layout[::2][:2],layout+debug]):
        maps[base+k]=items
        rec(base+k,title+" "+["standard","CSP","CSV","debug"][k],
            [("UDINT","Mapping "+str(i+1)) for i in range(len(items))])
rec(0x1c12,"RxPDO assign",[("UINT","Rx mapping")],[0,1])
rec(0x1c13,"TxPDO assign",[("UINT","Tx mapping")],[0,1])
assign={0x1c12:0x1600,0x1c13:0x1a00}
rx=set(maps[0x1603])
tx=set(maps[0x1a03])
def bits(i):
    return types[objects[i][0]][1] if i else 8

def save(path,data):
    if check:
        if path.read_text(encoding="utf8")!=data:
            raise SystemExit(f"Stale file {path}")
    else:
        path.parent.mkdir(parents=True,exist_ok=True)
        path.write_bytes(data.encode("utf8"))

# SSC 的子索引 0 占一个字，映射项按 32 位对齐存放。
banner="/* 由 tools/axis_catalog.py 生成 */"
out=[banner]
rows=["TOBJECT OBJMEM ApplicationObjDic[] = {"]
read=[banner,"switch (index) {"]
ids=[banner,"switch (index) {"]
for idx,pid in aliases.items():
    ids.append(f"case 0x{idx:04x}: return {pid};")
ids+=["default: return 0;","}"]
descs={}
for i in sorted(set(objects)|set(records)):
    key=f"{i:04x}"
    ptr="NULL"
    rd="read_sdo"
    wr="NULL"
    if i in objects:
        typ,name,value,write=objects[i]
        items=[(typ,name)]
        code="VAR"
        dtype=types[typ][0]
        access=[0] if write else []
        if i<0x3000 or i>=0x6000:
            read.append(f"case 0x{key}: {'result.real' if typ=='REAL' else 'result.raw'} = {value}; break;")
    else:
        name,items,access=records[i]
        code="ARR" if i in assign or i==0x1003 else "REC"
        dtype="PDOMAPPING" if i in maps else types[items[1][0]][0] if code=="ARR" else "RECORD"
        if i in maps:
            data=",".join(f"0x{j:04x}00{bits(j):02x}" for j in maps[i])
            out.append(f"static struct {{UINT16 n; UINT32 v[{len(items)-1}];}} obj{key} = {{{len(items)-1},{{{data}}}}};")
            rd="NULL"
        elif i in assign:
            out.append(f"static UINT16 obj{key}[2] = {{1,0x{assign[i]:04x}}};")
            rd="NULL"
        else:
            out.append(f"static UINT16 obj{key} = {len(items)-1};")
        ptr="&obj"+key
        name+=r"\000"+r"\000".join(n for _,n in items[1:])+r"\000\377"
    if access: wr="write_sdo" if i not in assign else "NULL"
    desc=[]
    for sub,(t,_) in enumerate(items):
        flags="ACCESS_READ"
        if sub in access: flags+="|ACCESS_WRITE_PREOP"
        if i in rx: flags+="|OBJACCESS_RXPDOMAPPING"
        if i in tx: flags+="|OBJACCESS_TXPDOMAPPING"
        desc.append(f"{{DEFTYPE_{types[t][0]},{types[t][1]},{flags}}}")
    seq=",".join(desc[:2] if code=="ARR" else desc)
    if seq not in descs:
        descs[seq]="desc"+key
        out.append(f"static OBJCONST TSDOINFOENTRYDESC OBJMEM desc{key}[] = {{{seq}}};")
    rows.append(f'    {{NULL,NULL,0x{key},{{DEFTYPE_{dtype},{len(items)-1}|(OBJCODE_{code}<<8)}},{descs[seq]},(const UCHAR *)"{name}",{ptr},{rd},{wr},0}},')
rows+=["    {NULL,NULL,0xffff,{0,0},NULL,NULL,NULL,NULL,NULL,0}","};"]
read+=["default: result.real = param; break;","}"]
for file,lines in [("axis_catalog",out+rows),("axis_values",read),("axis_alias",ids)]:
    save(stack/(file+".inc"),"\n".join(lines)+"\n")

tree=ET.parse(esi)
tree.find('Vendor/Name').text='AxisForge lab'
device=tree.find(".//Device")
def node(parent,name,value=None,**attrs):
    e=ET.SubElement(parent,name,attrs)
    if value is not None: e.text=str(value)
    return e

def hx(number):
    return f"#x{number:04X}"
def remove(parent,tags):
    for element in list(parent):
        if element.tag in tags: parent.remove(element)

remove(tree.find("Descriptions"),["Modules"])
remove(device,["Slots","RxPdo","TxPdo"])
device.find("Type").set("RevisionNo","#x00020111")
for el in device.findall("Name")+[device.find("Type")]: el.text="AxisForge"
device.find("Profile//ProfileNo").text="402"
for mode in device.findall("Dc/OpMode"): remove(mode,["CycleTimeSync1"])
device.find("Mailbox/CoE").set("Emergency","true")
for sm in device.findall("Sm"):
    if sm.text in ("Outputs","Inputs"): sm.set("DefaultSize","24" if sm.text=="Outputs" else "22")
    else: sm.set("MaxSize","256")
dic=device.find("Profile/Dictionary")
dt=dic.find("DataTypes")
od=dic.find("Objects")
keep={0x1000,0x1001,0x1008,0x1009,0x100a,0x1018,0x10f1,0x1c00,0x1c32,0x1c33}
for e in list(dt):
    n=e.findtext("Name")
    if (n.startswith("DT") and n[2:6].upper() not in ("1018","10F1","1C00","1C32","1C33")) or n.startswith("STRING"):
        dt.remove(e)
for n,b in [(k,str(v[1])) for k,v in types.items()]+[("STRING(9)",72),("STRING(5)",40)]:
    if not any(x.findtext("Name")==n for x in dt):
        t=node(dt,"DataType")
        node(t,"Name",n)
        node(t,"BitSize",b)
# 重建应用对象字典前先修正旧示例中的长度和同步默认值。
cfg="".join(h.read_bytes().decode("latin1") for h in stack.glob("*.h"))
sm_limit=int(re.search(r"#define\s+MAX_SM_EVENT_MISSED\s+(0x[0-9a-fA-F]+|\d+)",cfg)[1],0)
error_type = dt.find("DataType[Name='DT10F1']")
error_type.find("BitSize").text="64"
limit=error_type.findall("SubItem")[2]
limit.find("Type").text="UINT"
limit.find("BitSize").text="16"
for e in list(od):
    i=int(e.findtext("Index")[2:],16)
    if i not in keep: od.remove(e)
    if i==0x10f1:
        e.find("BitSize").text="64"
        for item,v in zip(e.findall(".//DefaultData"),["02","01000000",sm_limit.to_bytes(2,"little").hex()]):
            item.text=v
    if i in (0x1c32,0x1c33):
        items=e.findall(".//DefaultData")
        items[1].text="0000"
        items[3].text="0640"
        items[4].text=(500000).to_bytes(4,"little").hex()
        desc=dt.find(f"DataType[Name='DT{i:04X}']")
        for sub in desc.findall("SubItem"):
            num=int(sub.findtext("SubIdx"))
            attr=sub.find("Flags/Access")
            attr.text="rw" if num in (1,8,10) else "ro"
            attr.attrib.clear()
            if num==1: attr.set("WriteRestrictions","PreOP")
    if i==0x1000: e.find("Info/DefaultData").text="92010000"
    if i in (0x1008,0x1009,0x100a):
        s={0x1008:"AxisForge",0x1009:"1.4.0",0x100a:"1.2.0"}[i]
        e.find("Type").text=f"STRING({len(s)})"
        e.find("BitSize").text=str(8*len(s))
        remove(e,["Info"])
        info=ET.Element("Info")
        node(info,"DefaultData",s.encode().hex())
        e.insert(4,info)
    if i==0x1018:
        for entry,v in zip(e.findall("Info/SubItem")[1:],[9,0x26483052,0x20111,0]):
            if entry.find(".//DefaultData") is not None: entry.find(".//DefaultData").text=v.to_bytes(4,"little").hex()

def flags(el,writable,pdo=""):
    f=node(el,"Flags")
    node(f,"Access","rw" if writable else "ro",**({"WriteRestrictions":"PreOP"} if writable else {}))
    if pdo: node(f,"PdoMapping",pdo)

for i in sorted(objects):
    typ,n,_,w=objects[i]
    obj=node(od,"Object")
    node(obj,"Index",hx(i))
    node(obj,"Name",n)
    node(obj,"Type",typ)
    node(obj,"BitSize",bits(i))
    flags(obj,w,"R" if i in rx else "T" if i in tx else "")
for i,(name,items,writable) in sorted(records.items()):
    type_name=f"DT{i:04X}"
    t=node(dt,"DataType")
    node(t,"Name",type_name)
    total=16+sum(types[n][1] for n,_ in items[1:])
    node(t,"BitSize",total)
    obj=node(od,"Object")
    for k,v in [("Index",hx(i)),("Name",name),("Type",type_name),("BitSize",total)]: node(obj,k,v)
    info=node(obj,"Info")
    offset=0
    for sub,(typ,n) in enumerate(items):
        b=types[typ][1]
        item=node(t,"SubItem")
        for k,v in [("SubIdx",sub),("Name",n),("Type",typ),("BitSize",b),("BitOffs",offset)]: node(item,k,v)
        flags(item,sub in writable)
        offset+=16 if not sub else b
        default=None
        if not sub: default=0 if i==0x1003 else len(items)-1
        elif i in assign: default=assign[i]
        elif i in maps:
            j=maps[i][sub-1]
            default=(j<<16)+bits(j)
        if default is not None:
            item=node(info,"SubItem")
            node(item,"Name",n)
            node(node(item,"Info"),"DefaultData",default.to_bytes(b//8,"little").hex())
od[:]=sorted(od,key=lambda el:int(el.findtext("Index")[2:],16))
doc=["# AxisForge CoE","",
     "[主站配置与工程说明](../README.md)","",
     "首发、最近快照仍用 2400h、2420h。历史码查询 1003h。","", "SDO access. P = PRE-OP write, R = read, RP = read and PRE-OP write. Parameter IDs are decimal. All indices are hex.","",
     "|Index|Type|Access|Object / unit|","|---|---|---|---|"]
for e in od:
    i=int(e.findtext("Index")[2:],16)
    if i in records:
        name,items,w=records[i]
        for s,(typ,n) in enumerate(items):
            doc.append(f"|{i:04X}:{s}|{typ}|{'RP' if s in w else 'R'}|{name} / {n}|")
    elif i in keep:
        typ=e.findtext("Type")
        subs=dt.findall(f"DataType[Name='{typ}']/SubItem")
        if not subs: doc.append(f"|{i:04X}|{typ}|R|{e.findtext('Name')}|")
        for s in subs:
            doc.append(f"|{i:04X}:{s.findtext('SubIdx','-')}|{s.findtext('Type')}|{s.findtext('Flags/Access','-')}|{e.findtext('Name')} / {s.findtext('Name')}|")
    else:
        typ,n,_,w=objects[i]
        doc.append(f"|{i:04X}|{typ}|{'RP' if w else 'R'}|{n}|")
doc+=["","## PDO byte layout","","Little endian. Offsets in bytes. Pair the same suffix on SM2 and SM3.",""]
for i,layout in maps.items():
    base=i&0xff00
    tag,sm=("RxPdo","2") if base==0x1600 else ("TxPdo","3")
    m=ET.Element(tag,Fixed="1")
    if i==base: m.set("Sm",sm)
    device.insert(list(device).index(device.find("Mailbox")),m)
    node(m,"Index",hx(i))
    node(m,"Name",records[i][0])
    for other in range(base,base+4):
        if other!=i: node(m,"Exclude",hx(other))
    offset=0
    doc += [f"### {i:04X} {records[i][0]} ({sum(map(bits,layout))//8} B)","","|Offset|Index|Type|Name|","|---|---|---|---|"]
    for j in layout:
        t,n,_,_=objects.get(j,("USINT","Padding",None,0))
        entry=node(m,"Entry")
        node(entry,"Index",hx(j))
        if j: node(entry,"SubIndex",0)
        node(entry,"BitLen",bits(j))
        if j:
            node(entry,"Name",n)
            node(entry,"DataType",t)
        doc.append(f"|{offset}|{j:04X}|{t}|{n}|")
        offset+=bits(j)//8
    doc.append("")
    assert offset=={0x1600:24,0x1603:26,0x1a00:22,0x1a03:30}.get(i,6)
def indent(e,level=0):
    if len(e):
        e.text="\n"+"\t"*(level+1)
        for child in e:
            indent(child,level+1)
            child.tail=e.text
        e[-1].tail="\n"+"\t"*level
indent(tree.getroot())
save(esi,'<?xml version="1.0" encoding="UTF-8"?>\n'+ET.tostring(tree.getroot(),encoding="unicode")+"\n")
save(root/"docs/objects.md","\n".join(doc))
print(f"SSC/ESI: {len(fields)} parameter IDs, {len(od)} objects, {len(maps)} PDOs")
