"""Generate VS Code setup using the existing ARMCC compiler and ST debug tools.
Does not install extensions, flash, connect to probes, or change user settings.
"""
from pathlib import Path
import sys,os,re,json
ROOT=Path(__file__).resolve().parents[1]
HOME=Path.home()
def save(p,value):
    p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def tool(name,relative):
    parent=HOME/'AppData/Local/stm32cube/bundles'/name
    choices=[p/relative for p in parent.iterdir() if (p/relative).is_file()] if parent.exists() else []
    choices.sort(key=lambda p:tuple(int(x) for x in re.findall(r'\d+',p.relative_to(parent).parts[0])))
    if not choices:raise FileNotFoundError(f'Installed ST bundle not found: {name}/{relative}')
    return choices[-1]
def main():
    vs=ROOT/'.vscode';vs.mkdir(exist_ok=True)
    python=Path(sys.executable).as_posix()
    gdb=tool('gnu-gdb-for-stm32','bin/arm-none-eabi-gdb.exe').as_posix()
    server=tool('stlink-gdbserver','bin/ST-LINK_gdbserver.exe').as_posix()
    programmer=tool('programmer','bin/STM32_Programmer_CLI.exe')
    gcc=tool('gnu-tools-for-stm32','bin/arm-none-eabi-gcc.exe').as_posix()
    armcc=Path(os.environ.get('KEIL_ARMCC_BIN','D:/Keil_v5/ARM/ARMCC/bin'))
    if not (armcc/'armcc.exe').exists():raise FileNotFoundError('ARMCC5 not found; set KEIL_ARMCC_BIN')
    svds=list((HOME/'AppData/Local/stm32cube/packs').rglob('STM32F103*.svd'))
    if not svds:svds=list(Path('D:/Keil_v5/ARM/PACK').rglob('STM32F103*.svd'))
    matcher=[]
    for severity,word in [('warning','Warning'),('error','Error')]:
        matcher.append({'owner':'cpp','fileLocation':['relative','${workspaceFolder}'],'severity':severity,
            'pattern':{'regexp':rf'^"(.+)", line (\d+): {word}:\s*(.*)$','file':1,'line':2,'message':3}})
    def task(label,args,default=False):
        return {'label':label,'type':'process','command':python,'args':args,'options':{'cwd':'${workspaceFolder}'},
            'group':{'kind':'build','isDefault':default},'problemMatcher':matcher,
            'presentation':{'reveal':'always','panel':'shared','clear':True}}
    tasks=[task('OPS9: 构建调试版',['${workspaceFolder}/build.py','debug'],True),
           task('OPS9: 构建成品版',['${workspaceFolder}/build.py','product']),
           task('OPS9: 构建全部固件',['${workspaceFolder}/build.py','debug','product']),
           task('OPS9: 检查VS Code开发环境',['${workspaceFolder}/tools/verify_vscode.py'])]
    save(vs/'tasks.json',{'version':'2.0.0','tasks':tasks})
    common={'type':'stlinkgdbtarget','request':'launch','origin':'snippet','cwd':'${workspaceFolder}',
        'deviceName':'STM32F103C8','deviceCore':'Cortex-M3','gdb':gdb,'serverExe':Path(server).name,
        'serverCwd':str(Path(server).parent).replace('\\','/'),'serverCubeProgPath':programmer.parent.as_posix(),
        'serverInterface':'SWD','serverInterfaceFrequency':'1000','serverReset':'Software system reset',
        'serverVerify':True,'serverShared':False,'preBuild':'','runEntry':'main',
        'serverRtos':{'enabled':False},'serverSemihosting':{'enabled':False},
        'liveWatch':{'enabled':True,'samplesPerSecond':'4'}}
    if svds:common['svdPath']=svds[0].as_posix()
    configurations=[]
    for mode,label,pre in [('debug','OPS9 调试版：构建、下载并调试','OPS9: 构建调试版'),('product','OPS9 成品版：构建、下载并调试','OPS9: 构建成品版')]:
        configs=dict(common,name=label,preLaunchTask=pre)
        configs['imagesAndSymbols']=[{'imageFileName':f'${{workspaceFolder}}/build/{mode}/ops9_{mode}.hex',
                                      'symbolFileName':f'${{workspaceFolder}}/build/{mode}/ops9_{mode}.axf'}]
        configurations.append(configs)
    attach=dict(common,name='OPS9 调试版：连接已烧录程序（不下载）',serverReset='None',runEntry='')
    attach['imagesAndSymbols']=[{'symbolFileName':'${workspaceFolder}/build/debug/ops9_debug.axf'}]
    configurations.append(attach)
    save(vs/'launch.json',{'version':'0.2.0','configurations':configurations})
    inc=['${workspaceFolder}','${workspaceFolder}/vendor/CMSIS/Include','${workspaceFolder}/vendor/CMSIS/Device/ST/STM32F1xx/Include']
    save(vs/'c_cpp_properties.json',{'version':4,'configurations':[
        {'name':'OPS9 debug','compilerPath':gcc,'compilerArgs':['-mcpu=cortex-m3','-mthumb'],'intelliSenseMode':'gcc-arm',
         'includePath':inc,'defines':['STM32F103xB','OPS_DEBUG=1'],'cStandard':'c99','cppStandard':'c++17'},
        {'name':'OPS9 product','compilerPath':gcc,'compilerArgs':['-mcpu=cortex-m3','-mthumb'],'intelliSenseMode':'gcc-arm',
         'includePath':inc,'defines':['STM32F103xB','OPS_DEBUG=0'],'cStandard':'c99','cppStandard':'c++17'}]})
    save(vs/'settings.json',{'files.encoding':'utf8','files.associations':{'*.c':'c','*.h':'c'},
        'editor.tabSize':4,'editor.insertSpaces':True,'C_Cpp.default.configurationProvider':'',
        'C_Cpp.errorSquiggles':'enabled','debug.toolBarLocation':'docked',
        'search.exclude':{'**/build':True,'**/vendor':True},
        'files.exclude':{'**/__pycache__':True,'**/*.o':True,'**/*.crf':True,'**/*.d':True}})
    save(vs/'extensions.json',{'recommendations':['ms-vscode.cpptools','stmicroelectronics.stm32cube-ide-debug-stlink-gdbserver',
        'stmicroelectronics.stm32cube-ide-debug-core','stmicroelectronics.stm32cube-ide-registers']})
    save(vs/'ops9.tools.json',{'python':python,'armccBin':armcc.as_posix(),'gdb':gdb,'stlinkGdbServer':server,
        'cubeProgrammer':programmer.as_posix(),'intelliSenseGcc':gcc})
    save(ROOT/'OPS9.code-workspace',{'folders':[{'name':'OPS9 固件','path':'.'}],
        'settings':{'workbench.startupEditor':'readme','debug.openDebug':'openOnDebugBreak'}})
    print('VS Code configuration created. No target accessed.')
if __name__=='__main__':main()
