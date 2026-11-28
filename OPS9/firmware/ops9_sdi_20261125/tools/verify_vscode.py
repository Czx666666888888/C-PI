"""Offline validation of tool paths, STM32 debug schema, AXF symbols and tasks.
No ST-Link connection, target halt or flash programming.
"""
from pathlib import Path
import json,re,subprocess,sys
ROOT=Path(__file__).resolve().parents[1]
def main():
    tools=json.loads((ROOT/'.vscode/ops9.tools.json').read_text(encoding='utf-8'))
    for k,v in tools.items():
        assert Path(v).is_dir() if k=='armccBin' else Path(v).is_file(),(k,v)
    tasks=json.loads((ROOT/'.vscode/tasks.json').read_text(encoding='utf-8'))['tasks']
    launch=json.loads((ROOT/'.vscode/launch.json').read_text(encoding='utf-8'))['configurations']
    labels={t['label'] for t in tasks}
    ext=Path.home()/'.vscode/extensions'
    adapters=sorted(ext.glob('stmicroelectronics.stm32cube-ide-debug-stlink-gdbserver-*'))
    assert adapters,'STM32 ST-Link VS Code debug extension missing'
    package=json.loads((adapters[-1]/'package.json').read_text(encoding='utf-8'))
    props=package['contributes']['debuggers'][0]['configurationAttributes']['launch']['properties']
    native={'name','type','request','preLaunchTask'}
    for c in launch:
        assert c['type']=='stlinkgdbtarget'
        assert c['serverExe']=='ST-LINK_gdbserver.exe','serverExe must be a filename'
        assert c['liveWatch']['enabled'] and int(c['liveWatch']['samplesPerSecond'])==4
        assert all(k in props or k in native for k in c),set(c)-set(props)-native
        if c.get('preLaunchTask'):assert c['preLaunchTask'] in labels
        for image in c['imagesAndSymbols']:
            assert image.get('symbolFileName','').endswith('.axf'),'Use AXF symbols'
            if 'imageFileName' in image:
                assert image['imageFileName'].endswith('.hex'),'Download HEX, never ARMCC AXF'
            for key in ['imageFileName','symbolFileName']:
                if key in image:assert Path(image[key].replace('${workspaceFolder}',str(ROOT))).exists()
    gdb=[]
    for mode in ['debug','product']:
        image='build/'+mode+'/ops9_'+mode+'.axf'
        p=subprocess.run([tools['gdb'],'--nx','--batch','-ex','file '+image,'-ex','info address snap',
            '-ex','info address pose','-ex','info address imu','-ex','ptype HwSnapshot','-ex','list main'],cwd=ROOT,capture_output=True)
        text=p.stdout.decode('utf-8','replace')
        assert p.returncode==0 and 'static storage' in text and 'count[2]' in text,(mode,text,p.stderr)
        gdb.append({'target':mode,'exit_code':p.returncode,'symbols':['snap','pose','imu'],'source_listing_ok':'int main(void)' in text})
    # GNU compiler is ONLY used for code navigation/IntelliSense, not generating firmware.
    for mode in [1,0]:
        args=[tools['intelliSenseGcc'],'-mcpu=cortex-m3','-mthumb','-std=c99','-DSTM32F103xB','-DOPS_DEBUG='+str(mode),
            '-I.','-Ivendor/CMSIS/Include','-Ivendor/CMSIS/Device/ST/STM32F1xx/Include','-fsyntax-only',
            'main.c','platform.c','ops_core.c','system_stm32f1xx.c']
        p=subprocess.run(args,cwd=ROOT,capture_output=True)
        assert p.returncode==0,p.stderr.decode('utf-8','replace')
    result={'tools_exist':True,'launch_matches_installed_extension':True,'gdb':gdb,
        'hex_download_axf_symbols':True,'live_watch_samples_per_second':4,
        'intellisense_syntax_check':'debug and product passed','hardware_debug':'not started; no target accessed'}
    p=ROOT/'build/vscode_validation.json';p.parent.mkdir(exist_ok=True);p.write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=True,indent=2))
if __name__=='__main__':main()
