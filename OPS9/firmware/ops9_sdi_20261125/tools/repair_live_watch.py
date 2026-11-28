"""Reversible offline Live Watch UI repair for ST Debug Core 1.6.0.

No debug session, target access, compiler invocation, or launch.json changes.
The official provider is retained; only its creation and offline editing change.
Close/reload VS Code after applying or restoring. Extension updates may replace it.
"""
from pathlib import Path
import argparse
import hashlib
import json

MARKER = "/* OPS9_OFFLINE_LIVE_WATCH_V1 */"


def transform(source):
    edits = [
        ('i.commands.registerCommand("st-cube-debug-core.live-watch.removeExpr",this.removeLiveWatchExpr.bind(this)))}onInitializing',
         'i.commands.registerCommand("st-cube-debug-core.live-watch.removeExpr",this.removeLiveWatchExpr.bind(this))),this.setupLiveWatch()}setupLiveWatch(){this.liveWatchProvider||(this.liveWatchProvider=new r.LiveWatchTreeProvider(this.context),this.liveWatchTreeView=i.window.createTreeView("st-cube-debug-core.live-watch",{treeDataProvider:this.liveWatchProvider}),this.context.subscriptions.push(this.liveWatchTreeView),this.liveWatchTreeView.onDidExpandElement(e=>{this.liveWatchProvider?.expandChildren(e.element)}),this.liveWatchTreeView.onDidCollapseElement(e=>{e.element.expanded=!1}))}onInitializing'),
        ('(this.liveWatchProvider=new r.LiveWatchTreeProvider(this.context),this.liveWatchTreeView=i.window.createTreeView("st-cube-debug-core.live-watch",{treeDataProvider:this.liveWatchProvider}),this.liveWatchProvider.debugSessionStarted(e),this.liveWatchTreeView.onDidExpandElement(e=>{this.liveWatchProvider?.expandChildren(e.element)}),this.liveWatchTreeView.onDidCollapseElement(e=>{e.element.expanded=!1}))',
         '(this.setupLiveWatch(),this.liveWatchProvider.debugSessionStarted(e))'),
        ('e&&i.debug.activeDebugSession&&this.liveWatchProvider?.addWatchExpr(e,i.debug.activeDebugSession)',
         'e&&this.liveWatchProvider?.addWatchExpr(e,i.debug.activeDebugSession)'),
        ('this.variables.addNewExpr(e)&&this.refresh(t)',
         'this.variables.addNewExpr(e)&&(this.saveState(),this.refresh(t))'),
        ('this.variables.removeChild(e)&&this.fire()',
         'this.variables.removeChild(e)&&(this.saveState(),this.fire())'),
    ]
    for old, new in edits:
        if source.count(old) != 1:
            raise RuntimeError("Unsupported extension content; no file written: " + old[:90])
        source = source.replace(old, new, 1)
    return MARKER + "\n" + source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--extension-dir", type=Path, default=Path.home()/".vscode/extensions/stmicroelectronics.stm32cube-ide-debug-core-1.6.0-win32-x64")
    parser.add_argument("--apply", action="store_true", help="Apply guarded patch, preserving original bytes")
    parser.add_argument("--restore", action="store_true", help="Restore only if current bytes equal this patch")
    args = parser.parse_args()
    if args.apply and args.restore:
        parser.error("Choose apply or restore")
    root = args.extension_dir
    meta = json.loads((root/"package.json").read_text(encoding="utf-8"))
    if meta["name"] != "stm32cube-ide-debug-core" or meta["version"] != "1.6.0":
        raise RuntimeError("Only ST Debug Core 1.6.0 is supported")
    target = root/"lib/extension.js"
    backup = target.with_name("extension.js.ops9-original")
    current = target.read_bytes()
    original = backup.read_bytes() if backup.exists() else current
    if MARKER.encode() in original:
        raise RuntimeError("Original backup is missing or invalid")
    patched = transform(original.decode("utf-8")).encode("utf-8")
    if current not in (original, patched):
        raise RuntimeError("Extension changed independently; refusing overwrite")
    if args.restore:
        target.write_bytes(original)
        status = "restored"
    elif args.apply:
        if not backup.exists():
            with backup.open("xb") as stream:
                stream.write(original)
        target.write_bytes(patched)
        status = "patched"
    else:
        status = "already patched" if current == patched else "compatible; dry run only"
    print(json.dumps({"status": status, "extension": str(root),
        "original_sha256": hashlib.sha256(original).hexdigest(),
        "patched_sha256": hashlib.sha256(patched).hexdigest(),
        "target_access": False}, indent=2))


if __name__ == "__main__":
    main()
