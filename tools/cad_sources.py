"""Local CAD decoders. Extract geometry and occurrence transforms, never scene scripts."""
import base64
from dataclasses import dataclass
import json
import struct
from urllib.parse import unquote

import numpy as np

from arena.cad_package import check


@dataclass
class Part:
    names: tuple
    xyz: np.ndarray
    faces: np.ndarray
    transform: np.ndarray
    solid: dict | None = None  # exact STEP volume in m³ and central inertia in m⁵


def _transform(node):
    if 'matrix' in node:
        t = np.array(node['matrix'], dtype=float).reshape(4, 4).T
    else:
        x, y, z, w = node.get('rotation', (0, 0, 0, 1))
        check(abs(x*x+y*y+z*z+w*w-1) < 1e-5, 'glTF 旋转四元数错误')
        t = np.eye(4)
        t[:3, :3] = np.array([
            [1-2*y*y-2*z*z, 2*x*y-2*z*w, 2*x*z+2*y*w],
            [2*x*y+2*z*w, 1-2*x*x-2*z*z, 2*y*z-2*x*w],
            [2*x*z-2*y*w, 2*y*z+2*x*w, 1-2*x*x-2*y*y]
        ]) * node.get('scale', [1, 1, 1])
        t[:3, 3] = node.get('translation', [0, 0, 0])
    check(np.isfinite(t).all() and np.allclose(t[3], [0, 0, 0, 1]), 'glTF 节点变换错误')
    return t


def _buffer(folder, uri):
    if uri.startswith('data:'):
        prefix, raw = uri.split(',', 1)
        check(prefix.endswith(';base64'), 'glTF 内联数据需使用 base64')
        return base64.b64decode(raw, validate=True)
    path = (folder / unquote(uri)).resolve()
    check(path.is_relative_to(folder.resolve()) and path.suffix.lower() == '.bin',
          '仅允许 glTF 同目录及子目录的 .bin 资源')
    return path.read_bytes()


def gltf_parts(path):
    raw = path.read_bytes()
    blob = None
    if path.suffix.lower() == '.glb':
        magic, version, size, length, tag = struct.unpack_from('<4sIII4s', raw)
        check((magic, version, size, tag) == (b'glTF', 2, len(raw), b'JSON'), 'GLB 头部错误')
        doc = json.loads(raw[20:20+length])
        length_bin, tag = struct.unpack_from('<I4s', raw, 20+length)
        blob = raw[28+length:]
        check(tag == b'BIN\0' and len(blob) == length_bin, 'GLB 数据块错误')
    else:
        doc = json.loads(raw)
    check(doc['asset']['version'] == '2.0' and not doc.get('extensionsRequired'),
          '请导出无压缩 glTF 2.0 静态网格')
    buffers = []
    for buf in doc['buffers']:
        data = _buffer(path.parent, buf['uri']) if 'uri' in buf else blob
        check(data is not None and 0 <= buf['byteLength'] <= len(data), 'glTF 缓冲区错误')
        buffers.append(memoryview(data)[:buf['byteLength']])

    def read(index, point=False):
        acc = doc['accessors'][index]
        kind = acc['componentType']
        if point:
            check(kind == 5126 and acc['type'] == 'VEC3', 'POSITION 需要 float32 VEC3')
        else:
            check(kind in (5121, 5123, 5125) and acc['type'] == 'SCALAR', '索引必须是无符号整数')
        dtype = np.dtype({5126: '<f4', 5121: 'u1', 5123: '<u2', 5125: '<u4'}[kind])
        check('sparse' not in acc, '请展开 sparse accessor')
        view = doc['bufferViews'][acc['bufferView']]
        data = buffers[view['buffer']]
        begin, n = view.get('byteOffset', 0), view['byteLength']
        width = 3 if point else 1
        stride = view.get('byteStride', width*dtype.itemsize)
        check(begin >= 0 and 0 < n <= len(data)-begin and stride >= width*dtype.itemsize
              and acc['count'] >= 3, 'glTF 缓冲区范围错误')
        return np.ndarray((acc['count'], width), dtype, data[begin:begin+n],
                          offset=acc.get('byteOffset', 0), strides=(stride, dtype.itemsize))

    seen = set()

    def visit(index, parent, names):
        check(index not in seen, 'glTF 节点不能循环或重复引用')
        seen.add(index)
        node = doc['nodes'][index]
        t = parent @ _transform(node)
        names = (node.get('name', ''), *names)
        if 'mesh' in node:
            mesh = doc['meshes'][node['mesh']]
            for primitive in mesh['primitives']:
                check(primitive.get('mode', 4) == 4, '仅支持三角面 TRIANGLES')
                xyz = read(primitive['attributes']['POSITION'], True)
                xyz = xyz @ t[:3, :3].T + t[:3, 3]
                indices = (read(primitive['indices']).ravel() if 'indices' in primitive
                           else np.arange(len(xyz)))
                check(indices.max() < len(xyz) and np.isfinite(xyz).all(), '无效的顶点或面索引')
                yield Part((names[0], mesh.get('name', ''), *names[1:]), xyz,
                           indices.reshape(-1, 3), t)
        elif not node.get('children'):
            # Empty transforms are useful as camera / lidar reference frames.
            yield Part(names, t[:3, 3][None], np.empty((0, 3), dtype=int), t)
        for child in node.get('children', []):
            yield from visit(child, t, names)

    for root in doc['scenes'][doc.get('scene', 0)]['nodes']:
        yield from visit(root, np.eye(4), ())


def step_parts(path):
    """Traverse occurrence labels separately from product labels in an XCAF assembly."""
    try:
        from OCP.IFSelect import IFSelect_RetDone
        from OCP.STEPCAFControl import STEPCAFControl_Reader
        from OCP.TCollection import TCollection_ExtendedString
        from OCP.TDataStd import TDataStd_Name
        from OCP.TDF import TDF_Label, TDF_LabelSequence
        from OCP.TDocStd import TDocStd_Document
        from OCP.XCAFDoc import XCAFDoc_DocumentTool
    except ImportError as exc:
        raise ValueError('STEP 需要 OpenCascade。请在导入环境运行 uv pip install '
                         'cadquery-ocp-novtk==7.9.3.1.1，或从 CAD 软件导出 GLB。') from exc
    from tools.cad_extract5 import triangles, volume

    doc = TDocStd_Document(TCollection_ExtendedString('XCAF'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    check(reader.ReadFile(str(path)) == IFSelect_RetDone and reader.Transfer(doc), 'OpenCascade 无法解析 STEP')
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(label):
        attr = TDataStd_Name()
        if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
            return attr.Get().ToExtString()
        return ''

    def visit(label, transform, names):
        names = (name(label), *names)
        if shapes.IsReference_s(label):
            loc = shapes.GetLocation_s(label).Transformation()
            t = np.eye(4)
            t[:3] = [[loc.Value(i, j) for j in range(1, 5)] for i in range(1, 4)]
            t[:3, 3] *= .001
            transform = transform @ t
            ref = TDF_Label()
            check(shapes.GetReferredShape_s(label, ref), 'STEP 部件引用缺失')
            label = ref
            names = (names[0], name(label), *names[1:])
        if shapes.IsAssembly_s(label):
            children = TDF_LabelSequence()
            shapes.GetComponents_s(label, children)
            for j in range(1, children.Length()+1):
                yield from visit(children.Value(j), transform, names)
        else:
            shape = shapes.GetShape_s(label)
            vertices, faces, _ = triangles(shape, sys_max_faces)
            xyz = vertices @ transform[:3, :3].T + transform[:3, 3]
            yield Part(names, xyz, faces, transform, volume(shape))

    roots = TDF_LabelSequence()
    shapes.GetFreeShapes(roots)
    sys_max_faces = 2**31 - 1  # Keep full tessellation, without optional simplification.
    for i in range(1, roots.Length()+1):
        yield from visit(roots.Value(i), np.eye(4), ())
