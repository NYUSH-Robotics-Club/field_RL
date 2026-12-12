"""Package a local, prebuilt browser driving module with one validated vehicle."""
import argparse
from base64 import b64encode
import json
from pathlib import Path
from arena.cart import parse_vehicle


def pack(definition, module):
    config=parse_vehicle(definition).as_dict()
    if not 8 < len(module) <= 262144 or not module.startswith(b'\0asm\1\0\0\0'):
        raise ValueError('Expected a WebAssembly 1 module smaller than 257 KiB')
    return dict(schema='rm.car.v1',vehicle=config,wasm=b64encode(module).decode('ascii'))


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('motion',type=Path)
    cli.add_argument('module',type=Path)
    cli.add_argument('--output',type=Path,required=True)
    args=cli.parse_args()
    if not args.output.name.endswith('.rmcar.json') or args.output.resolve() in {
            args.motion.resolve(),args.module.resolve()}:
        cli.error('Specify a separate output ending in .rmcar.json')
    result=pack(json.loads(args.motion.read_text(encoding='utf-8')),args.module.read_bytes())
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(args.output)


if __name__=='__main__':
    main()
