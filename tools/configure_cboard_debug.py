"""Generate normal VS Code F5 build/download/debug configurations. No target access."""
from pathlib import Path
import copy
import json
ROOT = Path(__file__).resolve().parents[1]

def main():
    source=ROOT/'OPS9/firmware/ops9_sdi_20261125/.vscode/launch.json'
    template=json.loads(source.read_text(encoding='utf-8'))['configurations'][0]
    base={k:v for k,v in template.items() if k not in ('name','preLaunchTask','imagesAndSymbols','svdPath')}
    base.update(deviceName='STM32F407IGHx',deviceCore='Cortex-M4',serverExe='ST-LINK_gdbserver.exe',runEntry='main')
    for folder,prefix,script in ((ROOT,'firmware/','tools/build_firmware.ps1'),(ROOT/'firmware','','../tools/build_firmware.ps1')):
        image='${workspaceFolder}/'+prefix+'MDK-ARM/DJI C board/DJI C board'
        launch=copy.deepcopy(base)
        launch.update(name='C板：F5 编译、烧录并调试',cwd='${workspaceFolder}/'+prefix.rstrip('/') if prefix else '${workspaceFolder}',preLaunchTask='C板: Keil构建',imagesAndSymbols=[{'imageFileName':image+'.hex','symbolFileName':image+'.axf'}])
        attach=copy.deepcopy(launch)
        attach.pop('preLaunchTask')
        attach.update(name='C板：仅连接当前固件（不烧录）',serverReset='None',runEntry='',imagesAndSymbols=[{'symbolFileName':image+'.axf'}])
        configs={'launch.json':{'version':'0.2.0','configurations':[launch,attach]},'tasks.json':{'version':'2.0.0','tasks':[{'label':'C板: Keil构建','type':'process','command':'powershell.exe','args':['-NoProfile','-File','${workspaceFolder}/'+script,'-KeilPath','D:/Keil_v5/UV4/UV4.exe'],'group':{'kind':'build','isDefault':True},'problemMatcher':[]}]}}
        for name,value in configs.items():
            path=folder/'.vscode'/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print('F5 configurations written. No build, test, debug session or flash started.')
if __name__=='__main__':main()
