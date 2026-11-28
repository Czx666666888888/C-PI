"""Build real Cortex-M3 images with the installed Keil ARMCC5 toolchain.
No flashing, port access, or modification to the original project.
"""
from pathlib import Path
import subprocess,sys,shutil,json,hashlib,os,xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parent
WORK=ROOT.parents[1]
ORIG=WORK/'ops9-main/ops9-main/code'
BIN=Path(os.environ.get('KEIL_ARMCC_BIN','D:/Keil_v5/ARM/ARMCC/bin'))
def run(args,log):
    p=subprocess.run([str(x) for x in args],cwd=ROOT,capture_output=True)
    text=p.stdout.decode('utf-8','replace')+p.stderr.decode('utf-8','replace')
    with log.open('a',encoding='utf-8') as f:f.write('COMMAND: '+' '.join(map(str,args))+'\n'+text+'\n')
    if p.returncode:
        print(text);raise RuntimeError(f'{args[0]} exited {p.returncode}; see {log}')
    if text:print(text.encode('ascii','backslashreplace').decode())
    return text
def prepare():
    vendor=ROOT/'vendor/CMSIS'
    if not vendor.exists():shutil.copytree(ORIG/'Drivers/CMSIS',vendor)
    for name,src in [('system_stm32f1xx.c',ORIG/'Core/Src/system_stm32f1xx.c'),('startup_stm32f103xb.s',ORIG/'MDK-ARM/startup_stm32f103xb.s')]:
        dst=ROOT/name
        if not dst.exists():shutil.copy2(src,dst)
    p=ROOT/'startup_stm32f103xb.s'
    t=p.read_text(encoding='utf-8');t=t.replace('Stack_Size\t\tEQU     0x400','Stack_Size\t\tEQU     0x800');p.write_text(t,encoding='utf-8')
    scatter='''LR_IROM1 0x08000000 0x00010000 {
 ER_IROM1 0x08000000 0x00010000 {
  *.o (RESET, +First)
  *(InRoot$$Sections)
  .ANY (+RO)
 }
 RW_IRAM1 0x20000000 0x00005000 { .ANY (+RW +ZI) }
}
'''
    if not (ROOT/'ops9.sct').exists():(ROOT/'ops9.sct').write_text(scatter,encoding='ascii')
    # Produce a familiar Keil project with two targets and exact new sources.
    tools=ROOT/'tools';tools.mkdir(exist_ok=True)
    project_template=tools/'keil_template.uvprojx'
    if not project_template.exists():shutil.copy2(ORIG/'MDK-ARM/ops9.uvprojx',project_template)
    tree=ET.parse(project_template);top=tree.getroot();targets=top.find('Targets');template=ET.tostring(targets.find('Target'))
    targets.clear()
    for mode in ['debug','product']:
        target=ET.fromstring(template);targets.append(target)
        target.find('TargetName').text='OPS9_'+mode
        common=target.find('TargetOption/TargetCommonOption')
        for key,val in {'OutputDirectory':'..\\build\\'+mode+'\\','OutputName':'ops9_'+mode,'CreateHexFile':'1'}.items():common.find(key).text=val
        common.find('AfterMake/RunUserProg2').text='0'
        cads=target.find('TargetOption/TargetArmAds/Cads')
        cads.find('VariousControls/Define').text='STM32F103xB,OPS_DEBUG='+('1' if mode=='debug' else '0')
        cads.find('VariousControls/IncludePath').text='..;..\\vendor\\CMSIS\\Include;..\\vendor\\CMSIS\\Device\\ST\\STM32F1xx\\Include'
        c99=cads.find('uC99')
        if c99 is not None:c99.text='1'
        if cads.find('Optim') is not None:cads.find('Optim').text='3'
        ld=target.find('TargetOption/TargetArmAds/LDads')
        ld.find('umfTarg').text='0';ld.find('useFile').text='1';ld.find('ScatterFile').text='..\\ops9.sct'
        misc=target.find('TargetOption/TargetArmAds/ArmAdsMisc')
        if misc.find('useUlib') is not None:misc.find('useUlib').text='1'
        group=target.find('Groups');group.clear();g=ET.SubElement(group,'Group');ET.SubElement(g,'GroupName').text='OPS9_SDI';files=ET.SubElement(g,'Files')
        for name in ['main.c','platform.c','ops_core.c','vendor/witmotion/wit_c_sdk.c','system_stm32f1xx.c','startup_stm32f103xb.s']:
            f=ET.SubElement(files,'File');ET.SubElement(f,'FileName').text=name;ET.SubElement(f,'FileType').text='2' if name.endswith('.s') else '1';ET.SubElement(f,'FilePath').text='..\\'+name
    mdk=ROOT/'MDK-ARM';mdk.mkdir(exist_ok=True)
    # Preserve user ST-Link/Keil settings when building from VS Code.
    if not (mdk/'OPS9_SDI.uvprojx').exists():tree.write(mdk/'OPS9_SDI.uvprojx',encoding='utf-8',xml_declaration=True)
def build(mode):
    out=ROOT/'build'/mode;out.mkdir(parents=True,exist_ok=True);log=out/'build.log';log.write_text('',encoding='utf-8')
    sources=['ops_core.c','vendor/witmotion/wit_c_sdk.c','system_stm32f1xx.c']+(['core_tests.c','platform.c'] if mode=='tests' else ['platform.c','main.c'])
    objs=[]
    for src in sources:
        obj=out/(Path(src).stem+'.o');objs.append(str(obj.relative_to(ROOT)))
        cmd=[BIN/'armcc.exe','--cpu','Cortex-M3','--thumb','--c99','-O2','-g','--split_sections','--library_type=microlib',
             '-DSTM32F103xB','-DOPS_DEBUG='+('1' if mode=='debug' else '0'),'-I.','-Ivendor/CMSIS/Include','-Ivendor/CMSIS/Device/ST/STM32F1xx/Include','-c',src,'-o',obj.relative_to(ROOT)]
        run(cmd,log)
    startup=out/'startup.o';objs.append(str(startup.relative_to(ROOT)))
    run([BIN/'armasm.exe','--cpu','Cortex-M3','--pd','__MICROLIB SETA 1','-g','startup_stm32f103xb.s','-o',startup.relative_to(ROOT)],log)
    image=out/('ops9_'+mode+'.axf')
    run([BIN/'armlink.exe','--cpu','Cortex-M3','--library_type=microlib','--scatter','ops9.sct','--entry','Reset_Handler','--map','--info','sizes,totals','--list',str((out/'link.map').relative_to(ROOT)),*objs,'-o',image.relative_to(ROOT)],log)
    for flag,suffix in [('--i32','.hex'),('--bin','.bin')]:run([BIN/'fromelf.exe',flag,'--output',str(image.with_suffix(suffix).relative_to(ROOT)),image.relative_to(ROOT)],log)
    report={p.name:dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in out.glob('ops9_*') if p.suffix in ['.hex','.bin','.axf']}
    (out/'artifacts.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print('BUILT',mode,report)
if __name__=='__main__':
    prepare()
    for mode in (sys.argv[1:] or ['debug','product','tests']):build(mode)
