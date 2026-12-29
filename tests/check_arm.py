"""依据 Template.uvprojx 用 ARM Compiler 6 在本地编译和链接，不烧录。"""
import os
import pathlib
import subprocess as sp
import sys
from concurrent.futures import ThreadPoolExecutor
from xml.etree import ElementTree

out = pathlib.Path(__file__).resolve().parents[1] / 'build' / 'arm'
out.mkdir(parents=True,exist_ok=True)
os.chdir(out)
bin_dir = pathlib.Path(os.getenv('ARMCLANG_BIN', 'C:/Keil_v5/ARM/ARMCLANG/bin'))
mdk = pathlib.Path('../../MDK-ARM')
target = ElementTree.parse(mdk / 'Template.uvprojx').find('./Targets/Target')
ads = target.find('./TargetOption/TargetArmAds')
defs = ads.findtext('Cads/VariousControls/Define').split(',')
includes = ads.findtext('Cads/VariousControls/IncludePath').split(';')
micro = ads.findtext('ArmAdsMisc/useUlib') == '1'
opts = ['--target=arm-arm-none-eabi', '-mcpu=cortex-m4', '-mfpu=fpv4-sp-d16',
        '-mfloat-abi=hard', '-mthumb', '-g', '-fshort-enums', '-fshort-wchar', '-ffunction-sections',
        '-std=c99', '-O' + str(int(ads.findtext('Cads/Optim'))-1), '-D__UVISION_VERSION=529',
        '-D_RTE_', '-I../../MDK-ARM/RTE/_Template', '-Wall']
opts += ['-D' + x for x in defs if x] + ['-I' + str(mdk / p) for p in includes if p]
if micro: opts.append('-D__MICROLIB')
opts += sys.argv[1:]
# 工程树还包含头文件、说明文档和仅供浏览的 boot 源码。
sources = [mdk / f.findtext('FilePath') for f in target.findall('./Groups/Group/Files/File')
           if f.findtext('FileType') != '5'
           and f.findtext('FileOption/CommonProperty/IncludeInBuild') != '0']
def run(tool, args):
    proc = sp.run([str(bin_dir / (tool+'.exe')), *args],stdout=sp.PIPE,stderr=sp.STDOUT)
    return proc.returncode, proc.stdout.decode('utf-8','replace')
def compile_one(src):
    obj = src.stem + '.o'
    if src.suffix.lower() == '.s':
        arg = ['--cpu=Cortex-M4.fp.sp','-g','-o',obj,str(src)]
        if micro: arg += ['--pd','__MICROLIB SETA 1']
        return run('armasm',arg)
    if src.suffix.lower() == '.lib': return 0, ''
    return run('armclang',opts+['-c',str(src),'-o',obj])

def scatter():
    if ads.findtext('LDads/ScatterFile'):
        return str(mdk / ads.findtext('LDads/ScatterFile'))
    mem = ads.find('ArmAdsMisc/OnChipMemories')
    rom = ' '.join(mem.findtext('OCR_RVCT4/'+k) for k in ('StartAddress','Size'))
    ram = ' '.join(mem.findtext('OCR_RVCT9/'+k) for k in ('StartAddress','Size'))
    path = pathlib.Path('check.sct')
    path.write_text(f'''LR_IROM1 {rom} {{
 ER_IROM1 {rom} {{
   *.o (RESET, +First)
   *(InRoot$$Sections)
   .ANY (+RO)
   .ANY (+XO)
 }}
 RW_IRAM1 {ram} {{
   .ANY (+RW +ZI)
 }}
}}
''')
    return str(path)
print(run('armclang',['--version'])[1].strip())
with ThreadPoolExecutor(max_workers=4) as pool:
    results=list(pool.map(compile_one,sources))
log = ''.join(r[1] for r in results)
pathlib.Path('compile.log').write_text(log,encoding='utf-8')
errors = [r for r in results if r[0]]
print('Compiled %d files, %d failed, %d warning(s)' % (len(sources), len(errors), log.count('warning:')))
if errors:
    print(errors[0][1][:1500])
    sys.exit(1)
objs = [s.stem+'.o' if s.suffix.lower()!='.lib' else str(s) for s in sources]
assert len(set(objs))==len(objs)
link = ['--cpu=Cortex-M4.fp.sp','--scatter='+scatter(),'--map','--symbols','--xref','--list=check.map','--info=sizes,totals','--callgraph','-o','check.axf']
if micro: link.append('--library_type=microlib')
status,log = run('armlink',link+objs)
pathlib.Path('link.log').write_text(log,encoding='utf-8')
print(log[:1200])
if not status:
    print(pathlib.Path('check.map').read_text(errors='replace')[-550:])
sys.exit(status)
