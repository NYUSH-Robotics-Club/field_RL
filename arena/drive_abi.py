"""Small structural guard for untrusted RM Drive v1 modules.

The JS engine validates the full WebAssembly binary. Before instantiation we
also require exact signatures, no startup hook or imports, and modest initial
table and memory sizes. JS function arity alone cannot distinguish f32/i32.
"""
import io


_SIGNATURES = {
    b'abi': (b'', b'\x7f'),
    b'step': (b'\x7d'*6 + b'\x7f'*2, b''),
    **{name: (b'', b'\x7d') for name in (b'forward', b'left', b'ccw')},
}


def _require(ok):
    if not ok:
        raise ValueError('需要无外部依赖、无启动函数且符合 drive.h 的 RM Drive v1 模块')


class _Reader(io.BytesIO):
    def uint(self):
        value = 0
        for shift in range(0, 35, 7):
            byte = self.read(1)
            _require(byte)
            value |= (byte[0] & 127) << shift
            if not byte[0] & 128:
                _require(value < 2**32)
                return value
        raise ValueError('无效的 WASM 长度')

    def vector(self):
        length = self.uint()
        _require(length <= 262144)
        data = self.read(length)
        _require(len(data) == length)
        return data


def validate_abi(module):
    src = _Reader(module)
    _require(src.read(8) == b'\0asm\1\0\0\0')
    signatures, functions, found = [], [], set()
    while tag := src.read(1):
        section = _Reader(src.vector())
        if tag == b'\x01':
            for _ in range(section.uint()):
                _require(section.read(1) == b'\x60')
                signatures.append((section.vector(), section.vector()))
        elif tag == b'\x02':
            _require(section.uint() == 0)
        elif tag == b'\x03':
            for _ in range(section.uint()):
                index = section.uint()
                _require(index < len(signatures))
                functions.append(signatures[index])
        elif tag in (b'\x04', b'\x05'):
            count = section.uint()
            _require(count <= 1)
            if count:
                if tag == b'\x04':
                    _require(section.read(1) == b'\x70')  # funcref
                _require(section.uint() in (0, 1))
                _require(section.uint() <= (4096 if tag == b'\x04' else 256))
        elif tag == b'\x07':
            for _ in range(section.uint()):
                name, kind, index = section.vector(), section.read(1), section.uint()
                if name in _SIGNATURES:
                    _require(kind == b'\0' and index < len(functions)
                             and functions[index] == _SIGNATURES[name])
                    found.add(name)
        elif tag == b'\x08':
            _require(False)
    _require(found == _SIGNATURES.keys())
