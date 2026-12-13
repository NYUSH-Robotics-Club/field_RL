"""Deploy the packaged CrossTunnel-Gen1 model definition into the repository.

Copies model.xml, physics.xml, robot.json, the display meshes and the preview
assets from a local CrossTunnel-Gen1 package, then regenerates SHA256SUMS so
the destination directory can be verified with 'shasum -a 256 -c SHA256SUMS'.
"""
import argparse
import hashlib
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SOURCE = Path('/Users/jin/Documents/ChatGPT/Infantry/CrossTunnel-Gen1')
DEFAULT_DEST = ROOT/'local-models/cross-definition'
MODEL_FILES = ('model.xml', 'physics.xml', 'robot.json')
MESH_SUFFIX = '.msh'


def digest(path):
    """Return the SHA-256 hex digest of one file."""
    h = hashlib.sha256()
    with path.open('rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def sync_files(source, dest, names):
    """Copy the named files over dest and report how many were written."""
    dest.mkdir(parents=True, exist_ok=True)
    written = 0
    for name in names:
        shutil.copy2(source/name, dest/name)
        written += 1
    return written


def sync_dir(source, dest, suffix=None):
    """Copy one source directory over dest, dropping files the source no longer has."""
    dest.mkdir(parents=True, exist_ok=True)
    wanted = {p.name: p for p in source.iterdir() if p.is_file()
              and (suffix is None or p.suffix == suffix)}
    for name, path in wanted.items():
        shutil.copy2(path, dest/name)
    for stale in dest.iterdir():
        if stale.is_file() and stale.name not in wanted:
            stale.unlink()
    return len(wanted)


def write_checksums(dest, names):
    """Write SHA256SUMS for every copied file, in 'shasum -a 256' format."""
    lines = [f'{digest(dest/name)}  {name}' for name in sorted(names)]
    (dest/'SHA256SUMS').write_text('\n'.join(lines)+'\n', encoding='utf8')
    return len(lines)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--source', type=Path, default=DEFAULT_SOURCE,
                     help='CrossTunnel-Gen1 源包目录（默认 %(default)s）')
    cli.add_argument('--dest', type=Path, default=DEFAULT_DEST,
                     help='部署目标目录，相对路径按仓库根目录解析（默认 local-models/cross-definition）')
    args = cli.parse_args()
    source = args.source.expanduser().resolve()
    dest = (args.dest.expanduser() if args.dest.is_absolute() else ROOT/args.dest).resolve()

    if not source.is_dir():
        print(f'错误：未找到 CrossTunnel-Gen1 源包 {source}', file=sys.stderr)
        print('请先准备好该模型定义包，或用 --source 指定正确的源包目录。', file=sys.stderr)
        return 2
    missing = [name for name in MODEL_FILES if not (source/name).is_file()]
    if missing or not (source/'meshes').is_dir():
        print(f'错误：源包 {source} 不完整', file=sys.stderr)
        print('缺少：' + '、'.join(missing + ([] if (source/'meshes').is_dir() else ['meshes/'])), file=sys.stderr)
        print('请使用完整的 CrossTunnel-Gen1 模型定义包。', file=sys.stderr)
        return 2

    models = sync_files(source, dest, MODEL_FILES)
    meshes = sync_dir(source/'meshes', dest/'meshes', MESH_SUFFIX)
    visual = sync_dir(source/'visual', dest/'visual')
    names = [f'meshes/{p.name}' for p in (dest/'meshes').iterdir() if p.is_file()]
    names += [f'visual/{p.name}' for p in (dest/'visual').iterdir() if p.is_file()]
    names += list(MODEL_FILES)
    total = write_checksums(dest, names)

    shown = dest.relative_to(ROOT) if dest.is_relative_to(ROOT) else dest
    print(f'已部署 CrossTunnel-Gen1 模型定义到 {shown}')
    print(f'  模型文件 {models} 个，显示网格 {meshes} 个，预览资源 {visual} 个')
    print(f'  SHA256SUMS 记录 {total} 条，可在目标目录执行 shasum -a 256 -c SHA256SUMS 校验')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
