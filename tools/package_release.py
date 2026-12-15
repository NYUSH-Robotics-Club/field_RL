"""Assemble a local handoff from known source files, without session state."""
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZIP_STORED, ZipFile
from tempfile import TemporaryDirectory
import argparse
import base64
import hashlib
from email.parser import Parser
import csv

from tools.scene import PROJECT, REVISION, load_reference


def verified_uv(archive, release):
    with ZipFile(archive) as wheel:
        prefix = 'uv-0.13.15.dist-info/'
        meta = Parser().parsestr(wheel.read(prefix+'METADATA').decode())
        if meta['Name'] != 'uv' or meta['Version'] != '0.13.15':
            raise ValueError('Expected uv 0.13.15 windows wheel')
        checks = {f:d for f,d,n in csv.reader(wheel.read(prefix+'RECORD').decode().splitlines())}
        for src, name in [('uv-0.13.15.data/scripts/uv.exe','uv.exe'),
                          (prefix+'licenses/LICENSE-APACHE','LICENSE-APACHE'),
                          (prefix+'licenses/LICENSE-MIT','LICENSE-MIT')]:
            data = wheel.read(src)
            digest = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).decode().rstrip('=')
            if checks[src] != 'sha256='+digest:
                raise ValueError('Invalid wheel content')
            release.writestr('rm-sim/runtime/'+name, data)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--win-uv',type=Path,required=True)
    cli.add_argument('--output',type=Path,required=True)
    cli.add_argument('--team-model',action='store_true',help='Include the team chassis and its offline drive libraries')
    args=cli.parse_args()
    with TemporaryDirectory() as td:
        compressed=Path(td)/(REVISION+'.zip')
        assets=load_reference(PROJECT/'.cache'/compressed.name)
        with ZipFile(compressed,'w',compression=ZIP_DEFLATED,compresslevel=5) as geom:
            for k,v in assets.items():
                geom.writestr('reference/arena_mjcf/'+k,v)
        load_reference(compressed)
        with ZipFile(args.output,'w',compression=ZIP_DEFLATED,compresslevel=5) as release:
            for name in ['README.md','pyproject.toml','uv.lock','start.sh','start.cmd',
                         'check.cmd','check.sh','server.py','connect-mac.command','connect-pair-mac.command','.gitignore','.gitattributes']:
                release.write(PROJECT/name,'rm-sim/'+name)
            for folder in ['arena','deploy','docs','fields','profiles','tests','tools','web']:
                for file in sorted((PROJECT/folder).rglob('*')):
                    if file.is_file() and '__pycache__' not in file.parts and not file.name.startswith('.'):
                        release.write(file,'rm-sim/'+file.relative_to(PROJECT).as_posix())
            if args.team_model:
                for name in ('sentry-model.json','sentry-budget.json','sentry.glb',
                             'cross-model.json','cross-budget.json','cross.glb',
                             'cross-motion-linux-x86_64.so','cross-motion-darwin-arm64.dylib',
                             'geometry/frame.json','geometry/meshes.npz'):
                    source = PROJECT/'local-models'/name
                    if source.is_symlink():
                        raise ValueError('Expected a regular project file')
                    release.write(source,'rm-sim/local-models/'+name)
            release.write(compressed,'rm-sim/.cache/'+compressed.name,compress_type=ZIP_STORED)
            verified_uv(args.win_uv,release)
    with ZipFile(args.output) as release:
        if release.testzip():
            raise RuntimeError("Distribution integrity check failed")
        print(len(release.namelist()), 'files', args.output.stat().st_size, 'bytes')


if __name__ == '__main__':
    main()
