"""Configure VS Code for C-board navigation using the existing OPS9 ST tool paths.
Writes project settings only. Never starts a debug session or flashes hardware.
"""
from pathlib import Path
import copy
import json

ROOT = Path(__file__).resolve().parents[1]


def main():
    original = ROOT/'OPS9/firmware/ops9_sdi_20261125/.vscode/launch.json'
    template = json.loads(original.read_text(encoding='utf-8'))['configurations'][0]
    base = {k: v for k, v in template.items() if k not in
            ('name', 'preLaunchTask', 'imagesAndSymbols', 'svdPath')}
    base['deviceName'] = 'STM32F407IGHx'
    base['deviceCore'] = 'Cortex-M4'
    image = '${workspaceFolder}/MDK-ARM/DJI C board/DJI C board'
    download = copy.deepcopy(base)
    download.update(name='C板 OPS9：构建、下载并调试（会写Flash）',
                    preLaunchTask='C板: Keil构建',
                    imagesAndSymbols=[{'imageFileName': image+'.hex', 'symbolFileName': image+'.axf'}])
    attach = copy.deepcopy(base)
    attach.update(name='C板 OPS9：连接匹配固件（不下载，可能暂停）', serverReset='None', runEntry='',
                  imagesAndSymbols=[{'symbolFileName': image+'.axf'}])
    configs = {
        ROOT/'firmware/.vscode/launch.json': {'version': '0.2.0', 'configurations': [download, attach]},
        ROOT/'firmware/.vscode/tasks.json': {'version': '2.0.0', 'tasks': [{
            'label': 'C板: Keil构建', 'type': 'process', 'command': 'powershell.exe',
            'args': ['-NoProfile', '-File', '${workspaceFolder}/../tools/build_firmware.ps1'],
            'group': {'kind': 'build', 'isDefault': True}, 'problemMatcher': []}]},
        ROOT/'firmware/OPS9定位调试.code-workspace': {'folders': [{'name': 'C板 OPS9定位', 'path': '.'}]},
    }
    for path, value in configs.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print('C-board VS Code configuration generated. No target accessed.')


if __name__ == '__main__':
    main()
