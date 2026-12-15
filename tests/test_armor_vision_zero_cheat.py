"""Keep the RGB detector isolated from simulation state, including via aliases."""
import ast
from pathlib import Path
import unittest

MODULE = Path(__file__).resolve().parents[1] / 'arena' / 'armor_vision.py'
IMPORTS = {'collections', 'collections.abc', 'copy', 'dataclasses', 'json', 'math',
           'os', 'pathlib', 'numpy', 'mujoco', '.camera_config'}
FORBIDDEN = set('world carts armor_world qpos qvel xpos xmat mj_ray geom body geoms '
                'enable_depth_rendering enable_segmentation_rendering getattr setattr '
                'eval exec vars globals locals __import__ __dict__ __getattribute__'.split())


def audit(source):
    tree = ast.parse(source)
    parents = {c: p for p in ast.walk(tree) for c in ast.iter_child_nodes(p)}

    def require(condition, node):
        if not condition:
            raise AssertionError(f'line {node.lineno}: {ast.unparse(node)}')

    for node in ast.walk(tree):
        parent = parents.get(node)
        if isinstance(node, ast.Import):
            for alias in node.names:
                require(alias.name in IMPORTS, node)
                if alias.name == 'mujoco':
                    require(alias.asname == 'mj', node)
        elif isinstance(node, ast.ImportFrom):
            module = '.' * node.level + (node.module or '')
            require(module in IMPORTS - {'mujoco'}, node)
            if module == '.camera_config':
                require([item.name for item in node.names] == ['load_camera_config'], node)
        elif isinstance(node, ast.Attribute):
            require(node.attr not in FORBIDDEN, node)
            if node.attr in ('cam_xpos', 'cam_xmat', 'cam_fovy'):
                require(isinstance(parent, ast.Subscript)
                        and ast.unparse(parent.slice) == 'self.cam_id', node)
            if node.attr == 'scene':
                require(isinstance(parent, ast.Attribute) and parent.attr == 'camera', node)
        elif isinstance(node, ast.Name):
            require(node.id not in FORBIDDEN, node)
            if node.id == 'mj':
                require(isinstance(parent, ast.Attribute) and parent.attr == 'Renderer', node)
            if node.id == 'model':
                require((isinstance(parent, ast.Attribute) and parent.attr in ('camera', 'cam_fovy'))
                        or (isinstance(parent, ast.Call) and ast.unparse(parent.func) == 'mj.Renderer'
                            and parent.args[0] is node), node)
            if node.id == 'data':
                require((isinstance(parent, ast.Attribute) and parent.attr in ('cam_xpos', 'cam_xmat'))
                        or (isinstance(parent, ast.Call) and parent.args[0] is node
                            and ast.unparse(parent.func) == 'self._renderer.update_scene'
                            and any(k.arg == 'camera' and ast.unparse(k.value) == 'self.cam_name'
                                    for k in parent.keywords)), node)


class RGBIsolationTests(unittest.TestCase):
    def test_only_ego_camera_and_rgb_renderer(self):
        audit(MODULE.read_text(encoding='utf8'))

    def test_audit_rejects_other_channels(self):
        for source in ('world.carts[1]', 'cart.armor_world(data)', 'd.qpos', 'd.qvel',
                       'd.xpos', 'd.xmat', 'mj.mj_ray', 'from mujoco import mj_ray as trace',
                       'alias = data', 'data.cam_xpos[1]', 'model.geom(0)',
                       'getattr(d, "qpos")', 'renderer.scene.geoms',
                       'renderer.enable_depth_rendering()', 'from .world import World'):
            with self.subTest(source=source), self.assertRaises(AssertionError):
                audit(source)
